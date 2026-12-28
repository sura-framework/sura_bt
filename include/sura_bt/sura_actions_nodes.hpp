// Copyright 2026 Universitat Jaume I - IRSLab / CIRTESU
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <cstdint>
#include <mutex>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "behaviortree_cpp_v3/action_node.h"
#include "lifecycle_msgs/srv/change_state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "sura_actions/action/go_to_pose.hpp"
#include "sura_actions/action/go_to_pose_usv.hpp"
#include "sura_actions/action/orbit_point.hpp"
#include "sura_actions/action/surface.hpp"

namespace sura_bt
{

class SurfaceAction : public BT::StatefulActionNode
{
public:
  using Surface = sura_actions::action::Surface;
  using GoalHandleSurface = rclcpp_action::ClientGoalHandle<Surface>;
  using WrappedResult = GoalHandleSurface::WrappedResult;

  SurfaceAction(
    const std::string & name,
    const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  static const char * main_description();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  std::string actionName(const BT::NodeConfiguration & config) const;
  BT::NodeStatus handleResult(const WrappedResult & wrapped_result);
  void resetGoalState(bool active);

  rclcpp_action::Client<Surface>::SharedPtr action_client_;
  std::mutex goal_mutex_;
  GoalHandleSurface::SharedPtr goal_handle_;
  WrappedResult wrapped_result_;
  bool goal_active_{false};
  bool goal_response_received_{false};
  bool goal_rejected_{false};
  bool result_received_{false};
  bool cancel_requested_{false};
  uint64_t active_goal_id_{0};
  uint64_t next_goal_id_{0};
  double active_goal_timeout_{30.0};
  rclcpp::Time active_goal_start_time_;
};

class GoToPoseSurfaceBackend : public BT::StatefulActionNode
{
public:
  using GoToPoseUsv = sura_actions::action::GoToPoseUsv;
  using GoalHandleGoToPoseUsv = rclcpp_action::ClientGoalHandle<GoToPoseUsv>;
  using WrappedResult = GoalHandleGoToPoseUsv::WrappedResult;
  using ChangeState = lifecycle_msgs::srv::ChangeState;
  using GetState = lifecycle_msgs::srv::GetState;

  GoToPoseSurfaceBackend(
    const std::string & name,
    const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  static const char * main_description();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  std::string actionName(const BT::NodeConfiguration & config) const;
  std::string lifecycleNodeName(const BT::NodeConfiguration & config) const;
  bool prepareLifecycle(const rclcpp::Node::SharedPtr & ros_node, double timeout_sec);
  bool getLifecycleState(
    const rclcpp::Node::SharedPtr & ros_node,
    const std::string & lifecycle_node,
    uint8_t & state_id,
    double timeout_sec);
  bool changeLifecycleState(
    const rclcpp::Node::SharedPtr & ros_node,
    const std::string & lifecycle_node,
    uint8_t transition_id,
    double timeout_sec);
  void stopLifecycle(const rclcpp::Node::SharedPtr & ros_node, double timeout_sec);
  BT::NodeStatus handleResult(const WrappedResult & wrapped_result);
  void resetGoalState(bool active);

  rclcpp_action::Client<GoToPoseUsv>::SharedPtr action_client_;
  std::mutex goal_mutex_;
  GoalHandleGoToPoseUsv::SharedPtr goal_handle_;
  WrappedResult wrapped_result_;
  bool goal_active_{false};
  bool goal_response_received_{false};
  bool goal_rejected_{false};
  bool result_received_{false};
  bool cancel_requested_{false};
  uint64_t active_goal_id_{0};
  uint64_t next_goal_id_{0};
  double active_goal_timeout_{120.0};
  rclcpp::Time active_goal_start_time_;
};

class GoToPoseUnderwaterBackend : public BT::StatefulActionNode
{
public:
  using GoToPose = sura_actions::action::GoToPose;
  using GoalHandleGoToPose = rclcpp_action::ClientGoalHandle<GoToPose>;
  using WrappedResult = GoalHandleGoToPose::WrappedResult;
  using ChangeState = lifecycle_msgs::srv::ChangeState;
  using GetState = lifecycle_msgs::srv::GetState;

  GoToPoseUnderwaterBackend(
    const std::string & name,
    const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  static const char * main_description();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  std::string actionName(const BT::NodeConfiguration & config) const;
  std::string lifecycleNodeName(const BT::NodeConfiguration & config) const;
  bool prepareLifecycle(
    const rclcpp::Node::SharedPtr & ros_node,
    double timeout_sec);
  bool getLifecycleState(
    const rclcpp::Node::SharedPtr & ros_node,
    const std::string & lifecycle_node,
    uint8_t & state_id,
    double timeout_sec);
  bool changeLifecycleState(
    const rclcpp::Node::SharedPtr & ros_node,
    const std::string & lifecycle_node,
    uint8_t transition_id,
    double timeout_sec);
  void stopLifecycle(
    const rclcpp::Node::SharedPtr & ros_node,
    double timeout_sec);
  BT::NodeStatus handleResult(const WrappedResult & wrapped_result);
  void resetGoalState(bool active);

  rclcpp_action::Client<GoToPose>::SharedPtr action_client_;
  std::mutex goal_mutex_;
  GoalHandleGoToPose::SharedPtr goal_handle_;
  WrappedResult wrapped_result_;
  bool goal_active_{false};
  bool goal_response_received_{false};
  bool goal_rejected_{false};
  bool result_received_{false};
  bool cancel_requested_{false};
  uint64_t active_goal_id_{0};
  uint64_t next_goal_id_{0};
  double active_goal_timeout_{120.0};
  rclcpp::Time active_goal_start_time_;
};


class GoToPoseAction : public BT::StatefulActionNode
{
public:
  GoToPoseAction(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  static const char * main_description();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  BT::NodeStatus tickBackend();
  std::unique_ptr<BT::StatefulActionNode> backend_;
};

class OrbitPointAction : public BT::StatefulActionNode
{
public:
  using OrbitPoint = sura_actions::action::OrbitPoint;
  using GoalHandle = rclcpp_action::ClientGoalHandle<OrbitPoint>;
  using WrappedResult = GoalHandle::WrappedResult;

  OrbitPointAction(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  static const char * main_description();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  bool prepareLifecycle(const rclcpp::Node::SharedPtr & node);
  void stopLifecycle(const rclcpp::Node::SharedPtr & node);
  bool getLifecycleState(
    const rclcpp::Node::SharedPtr & node, uint8_t & state, double timeout_sec = 10.0);
  bool changeLifecycleState(
    const rclcpp::Node::SharedPtr & node, uint8_t transition, double timeout_sec = 10.0);
  void cancelGoal();
  void resetGoalState();

  rclcpp_action::Client<OrbitPoint>::SharedPtr action_client_;
  std::mutex goal_mutex_;
  GoalHandle::SharedPtr goal_handle_;
  WrappedResult wrapped_result_;
  bool goal_response_received_{false};
  bool goal_rejected_{false};
  bool result_received_{false};
  bool cancel_requested_{false};
  uint64_t active_goal_id_{0};
  uint64_t next_goal_id_{0};
  double active_goal_timeout_{310.0};
  rclcpp::Time active_goal_start_time_;
};

}  // namespace sura_bt
