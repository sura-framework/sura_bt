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

#include "rclcpp/rclcpp.hpp"

#include "behaviortree_cpp_v3/action_node.h"
#include "sura_msgs/msg/navigator.hpp"
#include "sura_msgs/msg/sura_velocity_command.hpp"
#include "sura_msgs/msg/sura_wrench_command.hpp"

namespace sura_bt
{

class SendWrench : public BT::SyncActionNode
{
public:
  SendWrench(
    const std::string & name,
    const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  static const char * main_description();

  BT::NodeStatus tick() override;

private:
  using WrenchCommand = sura_msgs::msg::SuraWrenchCommand;

  rclcpp::Publisher<WrenchCommand>::SharedPtr wrench_pub_;
};

class SendVelocity : public BT::SyncActionNode
{
public:
  SendVelocity(
    const std::string & name,
    const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  static const char * main_description();

  BT::NodeStatus tick() override;

private:
  using VelocityCommand = sura_msgs::msg::SuraVelocityCommand;

  rclcpp::Publisher<VelocityCommand>::SharedPtr velocity_pub_;
};

class ComputeAreaRecoveryForce : public BT::SyncActionNode
{
public:
  ComputeAreaRecoveryForce(
    const std::string & name,
    const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  static const char * main_description();

  BT::NodeStatus tick() override;

private:
  using Navigator = sura_msgs::msg::Navigator;

  void navigatorCallback(const Navigator::SharedPtr msg);

  rclcpp::Subscription<Navigator>::SharedPtr navigator_sub_;

  mutable std::mutex navigator_mutex_;
  Navigator::SharedPtr last_navigator_msg_;
};

}  // namespace sura_bt
