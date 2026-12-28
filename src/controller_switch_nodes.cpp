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

#include "sura_bt/controller_switch_nodes.hpp"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <map>
#include <optional>
#include <future>
#include <set>
#include <cmath>
#include <sstream>

#include "lifecycle_msgs/msg/state.hpp"
#include "sura_safety/diagnostics_monitor.hpp"

namespace sura_bt
{
namespace
{

std::string stripSlashes(std::string value)
{
  while (!value.empty() && value.front() == '/')
  {
    value.erase(value.begin());
  }
  while (!value.empty() && value.back() == '/')
  {
    value.pop_back();
  }
  return value;
}

std::string trim(std::string value)
{
  const auto not_space = [](unsigned char c) {
    return !std::isspace(c);
  };

  value.erase(
    value.begin(),
    std::find_if(value.begin(), value.end(), not_space));
  value.erase(
    std::find_if(value.rbegin(), value.rend(), not_space).base(),
    value.end());
  return value;
}

std::vector<std::string> splitControllers(const std::string & text)
{
  std::vector<std::string> controllers;
  std::stringstream stream(text);
  std::string item;

  while (std::getline(stream, item, ','))
  {
    item = trim(item);
    if (!item.empty())
    {
      controllers.push_back(item);
    }
  }

  return controllers;
}

std::optional<uint64_t> incidentGeneration(
  const BT::NodeConfiguration & config,
  const std::string & diagnostic)
{
  if (diagnostic.empty()) {
    return std::nullopt;
  }
  const auto monitor = config.blackboard->get<std::shared_ptr<sura_safety::DiagnosticsMonitor>>(
    "diagnostics_monitor");
  const std::string key = "safety_incident_generation:" + monitor->resolveName(diagnostic);
  uint64_t generation = 0;
  if (!config.blackboard->get(key, generation) || generation == 0) {
    return std::nullopt;
  }
  return generation;
}

bool isAllControllersRequest(const std::vector<std::string> & controllers)
{
  return controllers.size() == 1 && controllers.front() == "all";
}

std::vector<std::string> deduplicatePreservingOrder(const std::vector<std::string> & values)
{
  std::vector<std::string> result;
  std::set<std::string> seen;

  for (const auto & value : values)
  {
    if (seen.insert(value).second)
    {
      result.push_back(value);
    }
  }

  return result;
}

std::vector<std::string> stackForController(const std::string & controller)
{
  static const std::map<std::string, std::vector<std::string>> stacks{
    {"body_force", {"body_force"}},
    {"depth_hold", {"body_force", "depth_hold"}},
    {"body_velocity", {"body_force", "depth_hold", "body_velocity"}},
    {"stabilize", {"body_force", "stabilize"}},
    {"position_hold", {"body_force", "depth_hold", "body_velocity", "position_hold"}},
    {"mpc_4dof", {"body_force", "mpc_4dof"}},
    {"thruster_test_controller", {"thruster_test_controller"}},
    {"lights_controller", {"lights_controller"}}
  };

  const auto stack = stacks.find(controller);
  if (stack != stacks.end())
  {
    return stack->second;
  }

  return {controller};
}

std::vector<std::string> expandControllerStack(const std::vector<std::string> & controllers)
{
  std::vector<std::string> expanded;

  for (const auto & controller : controllers)
  {
    const auto stack = stackForController(controller);
    expanded.insert(expanded.end(), stack.begin(), stack.end());
  }

  return deduplicatePreservingOrder(expanded);
}

std::vector<std::string> orderLikeSwitchableControllers(
  const std::vector<std::string> & controllers,
  const std::vector<std::string> & switchable_controllers)
{
  std::vector<std::string> ordered;
  const std::set<std::string> requested(controllers.begin(), controllers.end());
  std::set<std::string> added;

  for (const auto & controller : switchable_controllers)
  {
    if (requested.count(controller) > 0 && added.insert(controller).second)
    {
      ordered.push_back(controller);
    }
  }

  for (const auto & controller : controllers)
  {
    if (added.insert(controller).second)
    {
      ordered.push_back(controller);
    }
  }

  return ordered;
}

std::vector<std::string> controllersNotInDesiredStack(
  const std::vector<std::string> & desired_stack,
  const std::vector<std::string> & switchable_controllers)
{
  std::vector<std::string> deactivate_controllers;
  const std::set<std::string> desired(desired_stack.begin(), desired_stack.end());

  for (const auto & controller : switchable_controllers)
  {
    if (desired.count(controller) == 0)
    {
      deactivate_controllers.push_back(controller);
    }
  }

  return deactivate_controllers;
}

std::string joinControllers(const std::vector<std::string> & controllers)
{
  std::stringstream controller_list;
  for (size_t i = 0; i < controllers.size(); ++i)
  {
    if (i > 0)
    {
      controller_list << ",";
    }
    controller_list << controllers[i];
  }

  return controller_list.str();
}

int64_t secondsToNanoseconds(double seconds)
{
  if (!std::isfinite(seconds) || seconds < 0.0)
  {
    seconds = 0.0;
  }

  return static_cast<int64_t>(seconds * 1000000000.0);
}

void setTimeout(
  controller_manager_msgs::srv::SwitchController::Request & request,
  double timeout_sec)
{
  const auto timeout_ns = secondsToNanoseconds(timeout_sec);
  request.timeout.sec = static_cast<int32_t>(timeout_ns / 1000000000LL);
  request.timeout.nanosec = static_cast<uint32_t>(timeout_ns % 1000000000LL);
}

BT::PortsList activateControllerPorts()
{
  return {
    BT::InputPort<std::string>("robot_namespace", "Robot namespace whose controllers are changed."),
    BT::InputPort<std::string>(
      "controllers",
      "Comma-separated controller names to activate for the requested behavior.")
  };
}

BT::PortsList deactivateControllerPorts()
{
  return {
    BT::InputPort<std::string>("robot_namespace", "Robot namespace whose controllers are changed."),
    BT::InputPort<std::string>(
      "controllers",
      "Comma-separated controller names to deactivate, or 'all' for every switchable controller."),
    BT::InputPort<double>(
      "cooldown_sec",
      0.0,
      "Minimum time between repeated deactivation requests, in seconds."),
    BT::InputPort<std::string>(
      "incident_diagnostic", std::string{},
      "Safety condition identity used to distinguish incidents when once is true."),
    BT::InputPort<bool>(
      "once", false,
      "Deactivate once per incident when true; repeat after cooldown when false.")
  };
}

std::string requiredRobotNamespace(const BT::TreeNode & node)
{
  const auto robot_namespace = node.getInput<std::string>("robot_namespace");
  if (!robot_namespace || stripSlashes(robot_namespace.value()).empty())
  {
    throw BT::RuntimeError(node.name(), " requires a non-empty robot_namespace input");
  }
  return stripSlashes(robot_namespace.value());
}

std::string namespacedSystemName(
  const std::string & robot_namespace,
  const std::string & system)
{
  const auto normalized_system = stripSlashes(system);

  if (normalized_system.empty())
  {
    return normalized_system;
  }

  if (robot_namespace.empty() ||
    normalized_system.rfind(robot_namespace + "_", 0) == 0)
  {
    return normalized_system;
  }

  return robot_namespace + "_" + normalized_system;
}

BT::NodeStatus callSwitchController(
  const rclcpp::Node::SharedPtr & ros_node,
  const rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedPtr & client,
  const std::vector<std::string> & activate_controllers,
  const std::vector<std::string> & deactivate_controllers,
  bool strict,
  bool activate_asap,
  double timeout_sec)
{
  using SwitchController = controller_manager_msgs::srv::SwitchController;

  if (activate_controllers.empty() && deactivate_controllers.empty())
  {
    RCLCPP_WARN(
      ros_node->get_logger(),
      "[sura_bt] SwitchControllers requested with no controllers");
    return BT::NodeStatus::FAILURE;
  }

  if (!client->wait_for_service(std::chrono::duration<double>(timeout_sec)))
  {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_bt] switch_controller service is not available");
    return BT::NodeStatus::FAILURE;
  }

  auto request = std::make_shared<SwitchController::Request>();
  request->activate_controllers = activate_controllers;
  request->deactivate_controllers = deactivate_controllers;
  request->strictness = strict ?
    SwitchController::Request::STRICT :
    SwitchController::Request::BEST_EFFORT;
  request->activate_asap = activate_asap;
  setTimeout(*request, timeout_sec);

  auto future = client->async_send_request(request);
  const auto result = rclcpp::spin_until_future_complete(
    ros_node,
    future,
    std::chrono::duration<double>(timeout_sec));

  if (result != rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_bt] switch_controller request timed out");
    return BT::NodeStatus::FAILURE;
  }

  if (!future.get()->ok)
  {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_bt] switch_controller request failed");
    return BT::NodeStatus::FAILURE;
  }

  return BT::NodeStatus::SUCCESS;
}

bool allControllersInactive(
  const rclcpp::Node::SharedPtr & ros_node,
  const rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr & client,
  const std::vector<std::string> & controllers)
{
  if (controllers.empty() || !client->wait_for_service(std::chrono::milliseconds(500))) {
    return false;
  }
  auto request = std::make_shared<controller_manager_msgs::srv::ListControllers::Request>();
  auto future = client->async_send_request(request);
  if (rclcpp::spin_until_future_complete(
      ros_node, future, std::chrono::seconds(1)) != rclcpp::FutureReturnCode::SUCCESS)
  {
    return false;
  }
  const auto response = future.get();
  if (!response) {return false;}
  std::map<std::string, std::string> states;
  for (const auto & controller : response->controller) {
    states[controller.name] = controller.state;
  }
  for (const auto & name : controllers) {
    const auto state = states.find(name);
    if (state == states.end() || state->second != "inactive")
    {
      return false;
    }
  }
  return true;
}

std::vector<std::string> resolveControllers(
  const BT::NodeConfiguration & config,
  const std::string & controllers_text,
  const rclcpp::Node::SharedPtr & ros_node,
  const std::string & node_name)
{
  auto controllers = splitControllers(controllers_text);
  if (isAllControllersRequest(controllers))
  {
    controllers = config.blackboard->get<std::vector<std::string>>(
      "switchable_controllers");
    std::stringstream controller_list;
    for (size_t i = 0; i < controllers.size(); ++i)
    {
      if (i > 0)
      {
        controller_list << ",";
      }
      controller_list << controllers[i];
    }

    RCLCPP_INFO(
      ros_node->get_logger(),
      "[sura_bt] %s resolved controllers=\"all\" to: %s",
      node_name.c_str(),
      controller_list.str().c_str());
  }

  return controllers;
}

}  // namespace

rclcpp::Node::SharedPtr ControllerSwitchBase::getRosNode(
  const BT::NodeConfiguration & config)
{
  return config.blackboard->get<rclcpp::Node::SharedPtr>("ros_node");
}

std::vector<std::string> ControllerSwitchBase::getSwitchableControllers(
  const BT::NodeConfiguration & config)
{
  return config.blackboard->get<std::vector<std::string>>(
    "switchable_controllers");
}

std::string ControllerSwitchBase::switchControllerServiceName(
  const std::string & robot_namespace)
{
  const auto normalized_namespace = stripSlashes(robot_namespace);

  if (normalized_namespace.empty())
  {
    return "/controller/arbitrator/switch_controller";
  }

  return "/" + normalized_namespace + "/controller/arbitrator/switch_controller";
}

std::string ControllerSwitchBase::listControllerServiceName(
  const std::string & robot_namespace)
{
  const auto normalized_namespace = stripSlashes(robot_namespace);
  if (normalized_namespace.empty()) {
    return "/controller/controller_manager/list_controllers";
  }
  return "/" + normalized_namespace + "/controller/controller_manager/list_controllers";
}

std::string ControllerSwitchBase::hardwareComponentServiceName(
  const std::string & robot_namespace)
{
  const auto normalized_namespace = stripSlashes(robot_namespace);

  if (normalized_namespace.empty())
  {
    return "/controller/controller_manager/set_hardware_component_state";
  }

  return "/" + normalized_namespace +
    "/controller/controller_manager/set_hardware_component_state";
}

std::string ControllerSwitchBase::controllerInterlockServiceName(
  const std::string & robot_namespace)
{
  const auto normalized_namespace = stripSlashes(robot_namespace);

  if (normalized_namespace.empty())
  {
    return "/controller/arbitrator/controller_interlock";
  }

  return "/" + normalized_namespace + "/controller/arbitrator/controller_interlock";
}

ActivateControllers::ActivateControllers(
  const std::string & name,
  const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config)
{
  switch_client_ = getRosNode(config)->create_client<SwitchController>(
    switchControllerServiceName(requiredRobotNamespace(*this)));
}

BT::PortsList ActivateControllers::providedPorts()
{
  return activateControllerPorts();
}

const char * ActivateControllers::main_description()
{
  return "Activate the selected controller stack through the robot arbitrator; "
    "SUCCESS only after a successful service response.";
}

BT::NodeStatus ActivateControllers::tick()
{
  const auto ros_node = getRosNode(config());
  auto controllers_text = getInput<std::string>("controllers");
  if (!controllers_text)
  {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_bt] ActivateControllers requires controllers input");
    return BT::NodeStatus::FAILURE;
  }

  const auto controllers = splitControllers(controllers_text.value());
  if (isAllControllersRequest(controllers))
  {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_bt] ActivateControllers does not support controllers=\"all\"");
    return BT::NodeStatus::FAILURE;
  }

  const auto switchable_controllers = getSwitchableControllers(config());
  const auto desired_stack = orderLikeSwitchableControllers(
    expandControllerStack(controllers),
    switchable_controllers);
  const auto deactivate_controllers = controllersNotInDesiredStack(
    desired_stack,
    switchable_controllers);

  RCLCPP_INFO(
    ros_node->get_logger(),
    "[sura_bt] ActivateControllers resolved requested=\"%s\" to activate=\"%s\" deactivate=\"%s\"",
    controllers_text.value().c_str(),
    joinControllers(desired_stack).c_str(),
    joinControllers(deactivate_controllers).c_str());

  const auto status = callSwitchController(
    ros_node,
    switch_client_,
    desired_stack,
    deactivate_controllers,
    false,
    true,
    2.0);

  if (status == BT::NodeStatus::SUCCESS)
  {
    RCLCPP_INFO(
      ros_node->get_logger(),
      "[sura_bt] Activated controllers: %s",
      controllers_text.value().c_str());
  }

  return status;
}

DeactivateControllers::DeactivateControllers(
  const std::string & name,
  const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config)
{
  const auto robot_namespace = requiredRobotNamespace(*this);
  switch_client_ = getRosNode(config)->create_client<SwitchController>(
    switchControllerServiceName(robot_namespace));
  list_client_ = getRosNode(config)->create_client<controller_manager_msgs::srv::ListControllers>(
    listControllerServiceName(robot_namespace));
}

BT::PortsList DeactivateControllers::providedPorts()
{
  return deactivateControllerPorts();
}

const char * DeactivateControllers::main_description()
{
  return "Deactivate selected controllers through the robot arbitrator; SUCCESS after "
    "a successful response or confirmation that all selected controllers are inactive.";
}

BT::NodeStatus DeactivateControllers::tick()
{
  const auto ros_node = getRosNode(config());
  auto controllers_text = getInput<std::string>("controllers");
  if (!controllers_text)
  {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_bt] DeactivateControllers requires controllers input");
    return BT::NodeStatus::FAILURE;
  }

  const auto incident_diagnostic = getInput<std::string>("incident_diagnostic");
  const auto generation = incidentGeneration(
    config(), incident_diagnostic ? incident_diagnostic.value() : "");
  const bool once = getInput<bool>("once").value();
  if (once && !generation) {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_bt] DeactivateControllers once=true requires a tracked incident_diagnostic");
    return BT::NodeStatus::FAILURE;
  }
  if (once && handled_incident_generation_ == *generation) {
    return BT::NodeStatus::SUCCESS;
  }

  const auto controllers = resolveControllers(
    config(),
    controllers_text.value(),
    ros_node,
    "DeactivateControllers");

  auto cooldown_sec = getInput<double>("cooldown_sec");
  const double cooldown = cooldown_sec && cooldown_sec.value() > 0.0 ?
    cooldown_sec.value() : 0.0;

  const auto now = ros_node->now();
  if (cooldown > 0.0 && has_last_request_time_ &&
    !(generation && handled_incident_generation_ != 0 &&
      handled_incident_generation_ != *generation) &&
    (now - last_request_time_).seconds() < cooldown)
  {
    RCLCPP_DEBUG(
      ros_node->get_logger(),
      "[sura_bt] Skipping DeactivateControllers: cooldown %.3fs",
      cooldown);
    return BT::NodeStatus::SUCCESS;
  }

  const auto request_status = callSwitchController(
    ros_node,
    switch_client_,
    {},
    controllers,
    false,
    true,
    2.0);
  if (!allControllersInactive(ros_node, list_client_, controllers)) {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_bt] Deactivation is not confirmed: requested controllers are not all inactive");
    return BT::NodeStatus::FAILURE;
  }
  if (request_status == BT::NodeStatus::FAILURE) {
    RCLCPP_WARN(
      ros_node->get_logger(),
      "[sura_bt] Deactivation request failed, but all requested controllers are inactive");
  }

  if (generation) {handled_incident_generation_ = *generation;}
  last_request_time_ = now;
  has_last_request_time_ = true;

  RCLCPP_INFO(
    ros_node->get_logger(),
    "[sura_bt] Deactivated controllers: %s",
    controllers_text.value().c_str());
  return BT::NodeStatus::SUCCESS;
}

DeactivateSystem::DeactivateSystem(
  const std::string & name,
  const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config)
{
  hardware_client_ = getRosNode(config)->create_client<SetHardwareComponentState>(
    hardwareComponentServiceName(requiredRobotNamespace(*this)));
}

BT::PortsList DeactivateSystem::providedPorts()
{
  return {
    BT::InputPort<std::string>("robot_namespace", "Robot namespace whose hardware system is changed."),
    BT::InputPort<std::string>(
      "system",
      "Hardware system or component to deactivate."),
    BT::InputPort<double>(
      "cooldown_sec",
      5.0,
      "Minimum time between repeated deactivation requests for the same system, in seconds.")
  };
}

const char * DeactivateSystem::main_description()
{
  return "Deactivate one hardware component through ros2_control; retries after service failure "
    "and limits successful requests with cooldown_sec.";
}

BT::NodeStatus DeactivateSystem::tick()
{
  const auto ros_node = getRosNode(config());
  const double timeout = 5.0;
  auto system = getInput<std::string>("system");
  auto cooldown_sec = getInput<double>("cooldown_sec");
  const double cooldown = cooldown_sec && cooldown_sec.value() > 0.0 ?
    cooldown_sec.value() : 5.0;
  if (!system)
  {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_bt] DeactivateSystem requires system input");
    return BT::NodeStatus::FAILURE;
  }

  const std::string component_name = namespacedSystemName(requiredRobotNamespace(*this), system.value());
  if (component_name.empty())
  {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_bt] DeactivateSystem received empty system input");
    return BT::NodeStatus::FAILURE;
  }

  const auto now = ros_node->now();
  const auto last_request = last_request_time_.find(component_name);
  if (last_request != last_request_time_.end() &&
    (now - last_request->second).seconds() < cooldown)
  {
    RCLCPP_DEBUG(
      ros_node->get_logger(),
      "[sura_bt] Skipping DeactivateSystem for '%s': cooldown %.3fs",
      component_name.c_str(),
      cooldown);
    return BT::NodeStatus::SUCCESS;
  }

  if (!hardware_client_->wait_for_service(std::chrono::duration<double>(timeout)))
  {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_bt] set_hardware_component_state service is not available");
    return BT::NodeStatus::FAILURE;
  }

  auto request = std::make_shared<SetHardwareComponentState::Request>();
  request->name = component_name;
  request->target_state.id = lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE;
  request->target_state.label = "inactive";

  auto future = hardware_client_->async_send_request(request);
  const auto result = rclcpp::spin_until_future_complete(
    ros_node,
    future,
    std::chrono::duration<double>(timeout));

  if (result != rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_bt] set_hardware_component_state request timed out");
    return BT::NodeStatus::FAILURE;
  }

  const auto response = future.get();
  if (!response->ok)
  {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_bt] Failed to deactivate hardware component '%s'. current_state=%s",
      component_name.c_str(),
      response->state.label.c_str());
    return BT::NodeStatus::FAILURE;
  }

  last_request_time_[component_name] = now;

  RCLCPP_WARN(
    ros_node->get_logger(),
    "[sura_bt] System deactivated: %s",
    component_name.c_str());
  return BT::NodeStatus::SUCCESS;
}

SetControllerInterlock::SetControllerInterlock(
  const std::string & name,
  const BT::NodeConfiguration & config)
: BT::ActionNodeBase(name, config)
{
  interlock_client_ = getRosNode(config)->create_client<ControllerInterlock>(
    controllerInterlockServiceName(requiredRobotNamespace(*this)));
}

BT::PortsList SetControllerInterlock::providedPorts()
{
  return {
    BT::InputPort<std::string>("robot_namespace", "Robot namespace whose interlock is changed."),
    BT::InputPort<bool>(
      "enabled",
      "Whether the controller interlock should be enabled."),
    BT::InputPort<std::string>(
      "reason",
      "Mission-level reason for changing the controller interlock state."),
    BT::InputPort<std::string>(
      "controllers",
      std::string{},
      "Comma-separated controller names affected when the interlock is enabled.")
  };
}

const char * SetControllerInterlock::main_description()
{
  return "Compatibilidad: plataformas cuyo gestor de control exponga el servicio de interlock; "
    "los controladores seleccionados deben existir en esa configuración.";
}

BT::NodeStatus SetControllerInterlock::tick()
{
  auto enabled = getInput<bool>("enabled");
  if (!enabled) {return BT::NodeStatus::FAILURE;}
  return updateInterlock(enabled.value(), true);
}

BT::NodeStatus SetControllerInterlock::updateInterlock(bool enabled, bool repeat)
{
  const auto ros_node = getRosNode(config());
  auto reason = getInput<std::string>("reason");
  auto controllers_text = getInput<std::string>("controllers");

  if (!reason || trim(reason.value()).empty())
  {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_bt] SetControllerInterlock requires a non-empty reason");
    return BT::NodeStatus::FAILURE;
  }

  const std::string controllers_value = controllers_text ? controllers_text.value() : "";
  const auto selected = splitControllers(controllers_value);
  const std::vector<std::string> blocked_controllers = enabled ?
    (isAllControllersRequest(selected) ? getSwitchableControllers(config()) : selected) :
    std::vector<std::string>{};
  if (enabled && blocked_controllers.empty())
  {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_bt] SetControllerInterlock requires at least one controller when enabled=true");
    return BT::NodeStatus::FAILURE;
  }
  const auto now = ros_node->now();
  constexpr double repeat_cooldown_sec = 1.0;
  if (has_last_request_ &&
    last_enabled_ == enabled &&
    last_reason_ == reason.value() &&
    last_controllers_ == controllers_value &&
    (!repeat || (now - last_request_time_).seconds() < repeat_cooldown_sec))
  {
    return BT::NodeStatus::SUCCESS;
  }

  constexpr double timeout = 2.0;
  if (!interlock_client_->wait_for_service(std::chrono::duration<double>(timeout)))
  {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_bt] controller_interlock service is not available");
    return BT::NodeStatus::FAILURE;
  }

  auto request = std::make_shared<ControllerInterlock::Request>();
  request->command = ControllerInterlock::Request::SET;
  request->enabled = enabled;
  request->reason = reason.value();
  request->blocked_controllers = blocked_controllers;

  auto future = interlock_client_->async_send_request(request);
  const auto result = rclcpp::spin_until_future_complete(
    ros_node,
    future,
    std::chrono::duration<double>(timeout));

  if (result != rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_bt] controller_interlock request timed out");
    return BT::NodeStatus::FAILURE;
  }

  const auto response = future.get();
  if (!response->success)
  {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_bt] controller_interlock request failed: %s",
      response->message.c_str());
    return BT::NodeStatus::FAILURE;
  }

  if (enabled && (!has_last_request_ || !last_enabled_ ||
    last_reason_ != reason.value() || last_controllers_ != controllers_value))
  {
    RCLCPP_WARN(
      ros_node->get_logger(),
      "[sura_bt] Controller interlock enabled. reason=%s controllers=%s",
      reason.value().c_str(),
      controllers_value.c_str());
  }
  has_last_request_ = true;
  last_request_time_ = now;
  last_enabled_ = enabled;
  last_reason_ = reason.value();
  last_controllers_ = controllers_value;
  return BT::NodeStatus::SUCCESS;
}

BT::PortsList ControllersInterlock::providedPorts()
{
  return {
    BT::InputPort<std::string>("robot_namespace", "Robot namespace whose controllers are blocked."),
    BT::InputPort<std::string>("reason", "Reason used to release only this branch interlock."),
    BT::InputPort<std::string>("controllers", "Controllers blocked while this branch runs.")
  };
}

const char * ControllersInterlock::main_description()
{
  return "Block controllers while this branch runs; release when it is halted.";
}

BT::NodeStatus ControllersInterlock::tick()
{
  entered_ = true;
  // A failed service request is retried on the next tick without leaving the branch.
  updateInterlock(true, true);
  return BT::NodeStatus::RUNNING;
}

void ControllersInterlock::halt()
{
  if (entered_) {
    if (updateInterlock(false, false) == BT::NodeStatus::SUCCESS) {
      entered_ = false;
    } else {
      const auto reason = getInput<std::string>("reason");
      RCLCPP_ERROR(
        getRosNode(config())->get_logger(),
        "[sura_bt] Branch interlock release failed; reason=%s remains blocked",
        reason ? reason.value().c_str() : "unknown");
    }
  }
  SetControllerInterlock::halt();
}

BT::PortsList DiagnosticControllerInterlock::providedPorts()
{
  return {
    BT::InputPort<std::string>("robot_namespace", "Robot namespace whose interlock is changed."),
    BT::InputPort<std::string>("diagnostic", "Diagnostic controlling the interlock."),
    BT::InputPort<std::string>("reason", "Reason used to release only this interlock."),
    BT::InputPort<std::string>("controllers", "Comma-separated controllers to block, or 'all'."),
    BT::InputPort<std::string>("expected_state", "ERROR_OR_STALE",
      "Diagnostic level: ERROR, STALE, WARNING, or ERROR_OR_STALE."),
    BT::InputPort<bool>(
      "release_only_on_ok", false, "Once blocked, require an OK diagnostic to release this reason.")
  };
}

const char * DiagnosticControllerInterlock::main_description()
{
  return "Block controllers while the selected diagnostic matches; RUNNING while blocked, "
    "SUCCESS after release, and FAILURE on service errors.";
}

BT::NodeStatus DiagnosticControllerInterlock::tick()
{
  const auto diagnostic = getInput<std::string>("diagnostic");
  if (!diagnostic || diagnostic.value().empty()) {return BT::NodeStatus::FAILURE;}
  const auto monitor = config().blackboard->get<std::shared_ptr<sura_safety::DiagnosticsMonitor>>(
    "diagnostics_monitor");
  const auto status = monitor->getStatus(diagnostic.value());
  const auto exact_input = getInput<std::string>("expected_state");
  const auto exact = exact_input ? exact_input.value() : std::string{"ERROR_OR_STALE"};
  bool enabled = false;
  if (exact == "STALE") {
    enabled = !status || status->level == diagnostic_msgs::msg::DiagnosticStatus::STALE;
  } else if (exact == "ERROR") {
    enabled = status && status->level == diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  } else if (exact == "WARNING") {
    enabled = status && status->level == diagnostic_msgs::msg::DiagnosticStatus::WARN;
  } else if (exact == "ERROR_OR_STALE") {
    enabled = !status || status->level == diagnostic_msgs::msg::DiagnosticStatus::ERROR ||
      status->level == diagnostic_msgs::msg::DiagnosticStatus::STALE;
  } else {
    throw BT::RuntimeError("Unknown interlock expected_state: ", exact);
  }
  if (getInput<bool>("release_only_on_ok").value()) {
    if (enabled) {fault_active_ = true;}
    else if (status && status->level == diagnostic_msgs::msg::DiagnosticStatus::OK) {
      fault_active_ = false;
    }
  } else {
    fault_active_ = enabled;
  }
  const auto result = updateInterlock(fault_active_, fault_active_);
  if (result == BT::NodeStatus::SUCCESS && fault_active_)
  {
    return BT::NodeStatus::RUNNING;
  }
  return result;
}

}  // namespace sura_bt
