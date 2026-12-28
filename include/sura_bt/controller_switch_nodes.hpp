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

#include <map>
#include <cstdint>
#include <chrono>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "behaviortree_cpp_v3/action_node.h"
#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "controller_manager_msgs/srv/set_hardware_component_state.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "sura_msgs/srv/controller_interlock.hpp"

namespace sura_bt
{

class ControllerSwitchBase
{
protected:
  using SwitchController = controller_manager_msgs::srv::SwitchController;
  using SetHardwareComponentState =
    controller_manager_msgs::srv::SetHardwareComponentState;
  using ControllerInterlock = sura_msgs::srv::ControllerInterlock;

  static rclcpp::Node::SharedPtr getRosNode(
    const BT::NodeConfiguration & config);

  static std::vector<std::string> getSwitchableControllers(
    const BT::NodeConfiguration & config);

  static std::string switchControllerServiceName(const std::string & robot_namespace);

  static std::string listControllerServiceName(const std::string & robot_namespace);

  static std::string hardwareComponentServiceName(const std::string & robot_namespace);

  static std::string controllerInterlockServiceName(const std::string & robot_namespace);
};

class ActivateControllers : public BT::SyncActionNode, protected ControllerSwitchBase
{
public:
  ActivateControllers(
    const std::string & name,
    const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  static const char * main_description();

  BT::NodeStatus tick() override;

private:
  rclcpp::Client<SwitchController>::SharedPtr switch_client_;
};

class DeactivateControllers : public BT::SyncActionNode, protected ControllerSwitchBase
{
public:
  DeactivateControllers(
    const std::string & name,
    const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  static const char * main_description();

  BT::NodeStatus tick() override;

private:
  rclcpp::Client<SwitchController>::SharedPtr switch_client_;
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr list_client_;
  bool has_last_request_time_{false};
  rclcpp::Time last_request_time_;
  uint64_t handled_incident_generation_{0};
};

class DeactivateSystem : public BT::SyncActionNode, protected ControllerSwitchBase
{
public:
  DeactivateSystem(
    const std::string & name,
    const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  static const char * main_description();

  BT::NodeStatus tick() override;

private:
  rclcpp::Client<SetHardwareComponentState>::SharedPtr hardware_client_;
  std::map<std::string, rclcpp::Time> last_request_time_;
};

class SetControllerInterlock : public BT::ActionNodeBase, protected ControllerSwitchBase
{
public:
  SetControllerInterlock(
    const std::string & name,
    const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  static const char * main_description();

  BT::NodeStatus tick() override;
  void halt() override {setStatus(BT::NodeStatus::IDLE);}

protected:
  BT::NodeStatus updateInterlock(bool enabled, bool repeat);

private:
  rclcpp::Client<ControllerInterlock>::SharedPtr interlock_client_;
  bool has_last_request_{false};
  rclcpp::Time last_request_time_;
  bool last_enabled_{false};
  std::string last_reason_;
  std::string last_controllers_;
};

// Holds a controller interlock only while this behavior-tree branch is running.
class ControllersInterlock : public SetControllerInterlock
{
public:
  using SetControllerInterlock::SetControllerInterlock;
  static BT::PortsList providedPorts();
  static const char * main_description();
  BT::NodeStatus tick() override;
  void halt() override;
private:
  bool entered_{false};
};

class DiagnosticControllerInterlock : public SetControllerInterlock
{
public:
  using SetControllerInterlock::SetControllerInterlock;
  static BT::PortsList providedPorts();
  static const char * main_description();
  BT::NodeStatus tick() override;
private:
  bool fault_active_{false};
};

}  // namespace sura_bt
