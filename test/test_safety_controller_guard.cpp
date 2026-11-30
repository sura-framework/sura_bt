#include <atomic>
#include <thread>
#include <chrono>
#include <vector>

#include "gtest/gtest.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "controller_manager_msgs/srv/set_hardware_component_state.hpp"
#include "sura_bt/controller_switch_nodes.hpp"
#include "sura_msgs/srv/controller_interlock.hpp"
#include "sura_safety/diagnostics_monitor.hpp"

class SafetyControllerGuardTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    client_node = std::make_shared<rclcpp::Node>("safety_guard_test_client");
    server_node = std::make_shared<rclcpp::Node>("safety_guard_test_server");
    blackboard = BT::Blackboard::create();
    blackboard->set("ros_node", client_node);
    blackboard->set("switchable_controllers", std::vector<std::string>{"body_force", "depth_hold"});
    blackboard->set("diagnostics_monitor", std::make_shared<sura_safety::DiagnosticsMonitor>(
      client_node, "/test_safety_guard_diagnostics", "robot_a"));
    executor.add_node(server_node);
    server_thread = std::thread([this]() {executor.spin();});
  }

  void TearDown() override
  {
    executor.cancel();
    server_thread.join();
    executor.remove_node(server_node);
  }

  rclcpp::Node::SharedPtr client_node;
  rclcpp::Node::SharedPtr server_node;
  BT::Blackboard::Ptr blackboard;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::thread server_thread;
};

TEST_F(SafetyControllerGuardTest, DeactivatesOncePerBatteryIncident)
{
  using Switch = controller_manager_msgs::srv::SwitchController;
  std::atomic<int> requests{0};
  auto service = server_node->create_service<Switch>(
    "/robot_a/controller/arbitrator/switch_controller",
    [&requests](const std::shared_ptr<Switch::Request> request,
      std::shared_ptr<Switch::Response> response) {
      EXPECT_TRUE(request->activate_controllers.empty());
      EXPECT_EQ(request->deactivate_controllers.size(), 2u);
      ++requests;
      response->ok = true;
    });
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::DeactivateControllers>("DeactivateControllers");
  auto tree = factory.createTreeFromText(
    "<root main_tree_to_execute=\"Test\"><BehaviorTree ID=\"Test\">"
    "<DeactivateControllers robot_namespace=\"robot_a\" controllers=\"all\" "
    "cooldown_sec=\"3.0\" incident_diagnostic=\"Sensors/Battery\" once=\"true\"/>"
    "</BehaviorTree></root>", blackboard);
  const std::string key = "safety_incident_generation:/robot_a/Sensors/Battery";
  blackboard->set(key, uint64_t{1});
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests.load(), 1);
  blackboard->set(key, uint64_t{2});
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests.load(), 2);
}

TEST_F(SafetyControllerGuardTest, OnceFalseRepeatsDeactivation)
{
  using Switch = controller_manager_msgs::srv::SwitchController;
  std::atomic<int> requests{0};
  auto service = server_node->create_service<Switch>(
    "/robot_a/controller/arbitrator/switch_controller",
    [&requests](const std::shared_ptr<Switch::Request>,
      std::shared_ptr<Switch::Response> response) {
      ++requests;
      response->ok = true;
    });
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::DeactivateControllers>("DeactivateControllers");
  auto tree = factory.createTreeFromText(
    "<root main_tree_to_execute=\"Test\"><BehaviorTree ID=\"Test\">"
    "<DeactivateControllers robot_namespace=\"robot_a\" controllers=\"all\" "
    "cooldown_sec=\"0.0\" once=\"false\"/>"
    "</BehaviorTree></root>", blackboard);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests.load(), 2);
}

TEST_F(SafetyControllerGuardTest, InterlockAllBlocksEverySwitchableController)
{
  using Interlock = sura_msgs::srv::ControllerInterlock;
  std::vector<std::string> blocked;
  auto service = server_node->create_service<Interlock>(
    "/robot_a/controller/arbitrator/controller_interlock",
    [&blocked](const std::shared_ptr<Interlock::Request> request,
      std::shared_ptr<Interlock::Response> response) {
      blocked = request->blocked_controllers;
      response->success = true;
    });
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::SetControllerInterlock>("SetControllerInterlock");
  auto tree = factory.createTreeFromText(
    "<root main_tree_to_execute=\"Test\"><BehaviorTree ID=\"Test\">"
    "<SetControllerInterlock robot_namespace=\"robot_a\" enabled=\"true\" "
    "reason=\"battery_low\" controllers=\"all\"/>"
    "</BehaviorTree></root>", blackboard);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blocked, (std::vector<std::string>{"body_force", "depth_hold"}));
}

TEST_F(SafetyControllerGuardTest, SameIncidentDoesNotPollOrDeactivateAgain)
{
  using Switch = controller_manager_msgs::srv::SwitchController;
  using List = controller_manager_msgs::srv::ListControllers;
  std::atomic<int> deactivations{0};
  std::atomic<int> state_checks{0};
  auto switch_service = server_node->create_service<Switch>(
    "/robot_a/controller/arbitrator/switch_controller",
    [&deactivations](const std::shared_ptr<Switch::Request>,
      std::shared_ptr<Switch::Response> response) {
      ++deactivations;
      response->ok = true;
    });
  auto list_service = server_node->create_service<List>(
    "/robot_a/controller/controller_manager/list_controllers",
    [&state_checks](const std::shared_ptr<List::Request>,
      std::shared_ptr<List::Response> response) {
      ++state_checks;
      controller_manager_msgs::msg::ControllerState controller;
      controller.name = "body_force";
      controller.state = "active";
      response->controller.push_back(controller);
    });
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::DeactivateControllers>("DeactivateControllers");
  auto tree = factory.createTreeFromText(
    "<root main_tree_to_execute=\"Test\"><BehaviorTree ID=\"Test\">"
    "<DeactivateControllers robot_namespace=\"robot_a\" controllers=\"all\" "
    "incident_diagnostic=\"Sensors/Battery\" once=\"true\"/>"
    "</BehaviorTree></root>", blackboard);
  blackboard->set("safety_incident_generation:/robot_a/Sensors/Battery", uint64_t{1});
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(deactivations.load(), 1);
  std::this_thread::sleep_for(std::chrono::milliseconds(1050));
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  rclcpp::spin_some(client_node);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(state_checks.load(), 0);
  EXPECT_EQ(deactivations.load(), 1);
}

TEST_F(SafetyControllerGuardTest, DeactivatesThrustersOncePerBatteryIncident)
{
  using SetState = controller_manager_msgs::srv::SetHardwareComponentState;
  std::atomic<int> requests{0};
  auto service = server_node->create_service<SetState>(
    "/robot_a/controller/controller_manager/set_hardware_component_state",
    [&requests](const std::shared_ptr<SetState::Request> request,
      std::shared_ptr<SetState::Response> response) {
      EXPECT_EQ(request->name, "robot_a_thrusters");
      ++requests;
      response->ok = true;
    });
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::DeactivateSystem>("DeactivateSystem");
  auto tree = factory.createTreeFromText(
    "<root main_tree_to_execute=\"Test\"><BehaviorTree ID=\"Test\">"
    "<DeactivateSystem robot_namespace=\"robot_a\" system=\"thrusters\" "
    "cooldown_sec=\"3.0\" incident_diagnostic=\"Sensors/Battery\"/>"
    "</BehaviorTree></root>", blackboard);
  const std::string key = "safety_incident_generation:/robot_a/Sensors/Battery";
  blackboard->set(key, uint64_t{1});
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests.load(), 1);
  blackboard->set(key, uint64_t{2});
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests.load(), 2);
}

TEST_F(SafetyControllerGuardTest, DiagnosticInterlockFollowsErrorAndRetriesFailures)
{
  using Interlock = sura_msgs::srv::ControllerInterlock;
  using Array = diagnostic_msgs::msg::DiagnosticArray;
  using Status = diagnostic_msgs::msg::DiagnosticStatus;
  std::vector<bool> requests;
  bool accept = true;
  auto service = server_node->create_service<Interlock>(
    "/robot_a/controller/arbitrator/controller_interlock",
    [&](const std::shared_ptr<Interlock::Request> request,
      std::shared_ptr<Interlock::Response> response) {
      requests.push_back(request->enabled);
      response->success = accept;
    });
  auto publisher = client_node->create_publisher<Array>("/test_safety_guard_diagnostics", 10);
  auto publish = [&](unsigned char level) {
    Array msg;
    Status status;
    status.name = "/robot_a/Sensors/IMU";
    status.level = level;
    msg.status.push_back(status);
    for (int i = 0; i < 10; ++i) {
      publisher->publish(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      rclcpp::spin_some(client_node);
    }
  };
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::DiagnosticControllerInterlock>("DiagnosticControllerInterlock");
  auto tree = factory.createTreeFromText(
    "<root main_tree_to_execute=\"Test\"><BehaviorTree ID=\"Test\">"
    "<DiagnosticControllerInterlock robot_namespace=\"robot_a\" diagnostic=\"Sensors/IMU\" "
    "reason=\"imu_stale\" controllers=\"all\"/>"
    "</BehaviorTree></root>", blackboard);
  publish(Status::ERROR);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests, (std::vector<bool>{true}));
  publish(Status::OK);
  accept = false;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  accept = true;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests, (std::vector<bool>{true, false, false}));
  publish(Status::ERROR);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests, (std::vector<bool>{true, false, false, true}));
}

TEST_F(SafetyControllerGuardTest, FailedHardwareDeactivationIsNotCachedAsSuccess)
{
  using SetState = controller_manager_msgs::srv::SetHardwareComponentState;
  std::atomic<int> requests{0};
  auto service = server_node->create_service<SetState>(
    "/robot_a/controller/controller_manager/set_hardware_component_state",
    [&](const std::shared_ptr<SetState::Request>, std::shared_ptr<SetState::Response> response) {
      response->ok = ++requests > 1;
    });
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::DeactivateSystem>("DeactivateSystem");
  auto tree = factory.createTreeFromText(
    "<root><BehaviorTree ID=\"Test\"><DeactivateSystem robot_namespace=\"robot_a\" "
    "system=\"thrusters\" cooldown_sec=\"3.0\"/></BehaviorTree></root>", blackboard);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests.load(), 2);
}

TEST_F(SafetyControllerGuardTest, LeakBlocksAllUntilOkWithoutRepeatingRequests)
{
  using Interlock = sura_msgs::srv::ControllerInterlock;
  using Array = diagnostic_msgs::msg::DiagnosticArray;
  using Status = diagnostic_msgs::msg::DiagnosticStatus;
  std::vector<bool> requests;
  std::vector<std::string> blocked;
  auto service = server_node->create_service<Interlock>(
    "/robot_a/controller/arbitrator/controller_interlock",
    [&](const std::shared_ptr<Interlock::Request> request,
      std::shared_ptr<Interlock::Response> response) {
      EXPECT_EQ(request->reason, "leak");
      requests.push_back(request->enabled);
      blocked = request->enabled ? request->blocked_controllers : std::vector<std::string>{};
      response->success = true;
    });
  auto publisher = client_node->create_publisher<Array>("/test_safety_guard_diagnostics", 10);
  auto publish = [&](int level) {
    Array message;
    if (level >= 0) {
      Status status;
      status.name = "/robot_a/Sensors/LeakSensors";
      status.level = level;
      message.status.push_back(status);
    }
    for (int i = 0; i < 10; ++i) {
      publisher->publish(message);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      rclcpp::spin_some(client_node);
    }
  };
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::DiagnosticControllerInterlock>("DiagnosticControllerInterlock");
  auto tree = factory.createTreeFromText(
    "<root><BehaviorTree ID=\"Test\"><DiagnosticControllerInterlock "
    "robot_namespace=\"robot_a\" diagnostic=\"Sensors/LeakSensors\" reason=\"leak\" "
    "controllers=\"all\" stale_is_error=\"false\" release_only_on_ok=\"true\"/>"
    "</BehaviorTree></root>", blackboard);
  publish(Status::ERROR);
  ASSERT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blocked, (std::vector<std::string>{"body_force", "depth_hold"}));
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  for (int state : {static_cast<int>(Status::STALE), -1, static_cast<int>(Status::WARN)}) {
    publish(state);
    EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
    EXPECT_EQ(requests, (std::vector<bool>{true}));
  }
  publish(Status::OK);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(blocked.empty());
  EXPECT_EQ(requests, (std::vector<bool>{true, false}));
  publish(Status::ERROR);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests, (std::vector<bool>{true, false, true}));
}

TEST_F(SafetyControllerGuardTest, InterlockCanTargetOnlyStale)
{
  using Interlock = sura_msgs::srv::ControllerInterlock;
  using Array = diagnostic_msgs::msg::DiagnosticArray;
  using Status = diagnostic_msgs::msg::DiagnosticStatus;
  std::vector<bool> requests;
  auto service = server_node->create_service<Interlock>(
    "/robot_a/controller/arbitrator/controller_interlock",
    [&](const std::shared_ptr<Interlock::Request> req, std::shared_ptr<Interlock::Response> res) {
      requests.push_back(req->enabled); res->success = true;
    });
  auto publisher = client_node->create_publisher<Array>("/test_safety_guard_diagnostics", 10);
  auto publish = [&](unsigned char level) {
    Array message;
    Status status; status.name = "/robot_a/Sensors/IMU"; status.level = level;
    message.status.push_back(status);
    for (int i = 0; i < 10; ++i) {
      publisher->publish(message);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      rclcpp::spin_some(client_node);
    }
  };
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::DiagnosticControllerInterlock>("DiagnosticControllerInterlock");
  auto tree = factory.createTreeFromText(
    "<root><BehaviorTree ID=\"Test\"><DiagnosticControllerInterlock robot_namespace=\"robot_a\" "
    "diagnostic=\"Sensors/IMU\" expected_state=\"STALE\" reason=\"test_stale\" controllers=\"all\"/>"
    "</BehaviorTree></root>", blackboard);
  publish(Status::ERROR);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests, (std::vector<bool>{false}));
  publish(Status::STALE);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests, (std::vector<bool>{false, true}));
  publish(Status::OK);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests, (std::vector<bool>{false, true, false}));
}
