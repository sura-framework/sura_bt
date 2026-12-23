#!/usr/bin/env python3
"""Local ROS bridge for the SafetyErrorAsk event shown in Groot."""

import argparse
import json
import os
import time
from pathlib import Path

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

RUNNER = "/sura_bt_runner"
WORKSPACE = Path(os.environ.get("SURA_WS_META", Path(__file__).resolve().parents[3]))


def runners(node):
    """Return the running bt_runner nodes: one per robot, or one in the root for a fleet."""
    suffix = RUNNER + "/safety_ask"
    status_suffix = RUNNER + "/mission_status"
    found = set()
    for name, _ in node.get_topic_names_and_types():
        for ending in (suffix, status_suffix):
            if name.endswith(ending) and node.count_publishers(name) > 0:
                found.add(name[:-len(ending)] + RUNNER)
    return sorted(found)


def find_runner(node, robot, timeout_s):
    """Return the runner of a robot or, without a robot, the only one that is running."""
    if robot:
        return "/" + robot.strip("/") + RUNNER
    end = time.monotonic() + timeout_s
    found = runners(node)
    while not found and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        found = runners(node)
    if len(found) > 1:
        raise RuntimeError(f"Several robots are running, choose one with --robot: {', '.join(found)}")
    return found[0] if found else None


def listen(robot):
    rclpy.init()
    node = rclpy.create_node("sura_safety_ask_listener")
    qos = QoSProfile(depth=1)
    qos.reliability = ReliabilityPolicy.RELIABLE
    qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
    listened = set()

    def follow_runners():
        # A runner can start after this script, so new ones are looked for all the time.
        for runner in [find_runner(node, robot, 0.0)] if robot else runners(node):
            if runner in listened:
                continue
            listened.add(runner)
            node.create_subscription(
                String, runner + "/safety_ask",
                lambda msg: print(msg.data or "{}", flush=True), qos)
            node.create_subscription(
                String, runner + "/mission_status",
                lambda msg: print(json.dumps({"mission_status": json.loads(msg.data)},
                                             ensure_ascii=False), flush=True), qos)

    follow_runners()
    node.create_timer(1.0, follow_runners)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def mission_status(robot):
    rclpy.init()
    node = rclpy.create_node("sura_mission_status_reader")
    qos = QoSProfile(depth=1)
    qos.reliability = ReliabilityPolicy.RELIABLE
    qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
    received = []
    try:
        runner = find_runner(node, robot, 2.0)
        if runner is None:
            print("{}", flush=True)
            return
        node.create_subscription(
            String, runner + "/mission_status", lambda msg: received.append(msg.data), qos)
        end = time.monotonic() + 2.0
        while not received and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        print(received[-1] if received else "{}", flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def resolve(action, robot):
    rclpy.init()
    node = rclpy.create_node("sura_safety_ask_client")
    try:
        runner = find_runner(node, robot, 5.0)
        if runner is None:
            raise RuntimeError("No sura_bt_runner is running")
        service = f"{runner}/{action}_safety_ask"
        client = node.create_client(Trigger, service)
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f"Service unavailable: {service}")
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=20.0)
        if not future.done() or future.result() is None:
            raise RuntimeError(f"Service timed out: {service}")
        print(json.dumps({"success": bool(future.result().success), "message": future.result().message}), flush=True)
        if not future.result().success:
            raise SystemExit(1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def image_topics(robot):
    rclpy.init()
    node = rclpy.create_node("sura_safety_camera_discovery")
    try:
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        prefix = "/" + robot.strip("/") + "/"
        return sorted(
            topic for topic, types in node.get_topic_names_and_types()
            if topic.startswith(prefix) and "sensor_msgs/msg/Image" in types
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


def capture(robot, requested_topic=""):
    import cv2
    import numpy as np
    from cv_bridge import CvBridge
    from sensor_msgs.msg import Image

    topics = image_topics(robot)
    if not topics:
        raise RuntimeError(f"No image topics found for {robot}")
    if requested_topic and requested_topic not in topics:
        raise ValueError(f"Camera topic is not available for {robot}: {requested_topic}")
    topic = requested_topic or topics[0]
    rclpy.init()
    node = rclpy.create_node("sura_safety_photo_capture")
    images = []
    subscription = node.create_subscription(Image, topic, lambda msg: images.append(msg), 10)
    try:
        end = time.monotonic() + 8.0
        while not images and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not images:
            raise RuntimeError(f"No image received from {topic}")
        frame = CvBridge().imgmsg_to_cv2(images[0], desired_encoding="passthrough")
        if frame.dtype in (np.float32, np.float64):
            valid = np.isfinite(frame) & (frame > 0)
            if not valid.any():
                raise RuntimeError("Depth image has no valid pixels")
            low, high = np.percentile(frame[valid], [5, 95])
            frame = np.where(valid, np.clip((frame - low) * 255 / max(high - low, 0.01), 0, 255), 0).astype(np.uint8)
        elif frame.dtype == np.uint16:
            frame = cv2.convertScaleAbs(frame, alpha=255.0 / max(float(frame.max()), 1.0))
        elif images[0].encoding == "rgb8":
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        elif images[0].encoding == "rgba8":
            frame = cv2.cvtColor(frame, cv2.COLOR_RGBA2BGRA)
        output = WORKSPACE / "photos"
        output.mkdir(parents=True, exist_ok=True)
        path = output / f"safety_{robot}_{int(time.time() * 1000)}.png"
        if not cv2.imwrite(str(path), frame):
            raise RuntimeError(f"Could not write image to {path}")
        print(json.dumps({"photo": str(path), "topic": topic}), flush=True)
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


def bounded_value(value, depth=0):
    """Render ROS fields without serializing unbounded images or point clouds."""
    if depth >= 4:
        return "<nested value>"
    if isinstance(value, (bytes, bytearray, memoryview)):
        return {"length": len(value), "preview": list(value[:8])}
    if getattr(value, "ndim", 1) == 0 and hasattr(value, "item"):
        return value.item()
    if isinstance(value, (list, tuple)) or hasattr(value, "tolist"):
        length = len(value)
        return {"length": length, "values": [bounded_value(item, depth + 1) for item in value[:8]]}
    if hasattr(value, "get_fields_and_field_types"):
        return {key: bounded_value(getattr(value, key), depth + 1)
                for key in list(value.get_fields_and_field_types())[:24]}
    if isinstance(value, str):
        return value[:200]
    if hasattr(value, "item"):
        return value.item()
    return value


def sample_topic(topic):
    from rosidl_runtime_py.utilities import get_message
    from rclpy.qos import qos_profile_sensor_data

    if not topic.startswith("/") or topic == "/":
        raise ValueError("Use an absolute ROS topic name")
    rclpy.init()
    node = rclpy.create_node("sura_mission_topic_sample")
    subscription = None
    try:
        end = time.monotonic() + 2.0
        types = []
        while time.monotonic() < end:
            types = node.get_topic_names_and_types()
            matching = next((kinds for name, kinds in types if name == topic), [])
            if matching:
                break
            rclpy.spin_once(node, timeout_sec=0.1)
        else:
            raise RuntimeError(f"Topic not found: {topic}")
        if len(matching) != 1:
            raise RuntimeError(f"Topic has multiple message types: {topic}")
        received = []
        subscription = node.create_subscription(
            get_message(matching[0]), topic, received.append, qos_profile_sensor_data)
        end = time.monotonic() + 4.0
        while not received and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not received:
            raise RuntimeError(f"No recent message on {topic}")
        print(json.dumps({"topic": topic, "type": matching[0],
                          "received_at": time.time(), "value": bounded_value(received[0])},
                         ensure_ascii=False), flush=True)
    finally:
        if subscription is not None:
            node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=["listen", "status", "cameras", "capture", "sample", "resume", "abort"])
    parser.add_argument("--robot", default="")
    parser.add_argument("--topic", default="")
    args = parser.parse_args()
    try:
        if args.command == "listen":
            listen(args.robot)
        elif args.command == "status":
            mission_status(args.robot)
        elif args.command == "sample":
            sample_topic(args.topic)
        elif args.command in {"cameras", "capture"}:
            if not args.robot or "/" in args.robot:
                raise ValueError("--robot must be a robot namespace")
            if args.command == "cameras":
                print(json.dumps({"topics": image_topics(args.robot)}), flush=True)
            else:
                capture(args.robot, args.topic)
        else:
            resolve(args.command, args.robot)
    except Exception as error:
        print(json.dumps({"error": str(error)}), flush=True)
        raise SystemExit(1)


if __name__ == "__main__":
    main()
