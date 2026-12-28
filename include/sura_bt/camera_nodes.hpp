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

#include <mutex>
#include <string>

#include "behaviortree_cpp_v3/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace sura_bt
{

class TakePhoto : public BT::SyncActionNode
{
public:
  TakePhoto(
    const std::string & name,
    const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  static const char * main_description();

  BT::NodeStatus tick() override;

private:
  using ImageMsg = sensor_msgs::msg::Image;

  bool saveImage(
    const ImageMsg & image,
    const std::string & path,
    std::string & error) const;
  std::string makeOutputPath(
    const rclcpp::Node::SharedPtr & ros_node,
    const ImageMsg & image) const;

  mutable std::mutex image_mutex_;
};

}  // namespace sura_bt
