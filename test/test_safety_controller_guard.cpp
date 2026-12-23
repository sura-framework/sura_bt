#include <atomic>
#include <thread>
#include <chrono>
#include <filesystem>
#include <vector>

#include "gtest/gtest.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "controller_manager_msgs/srv/set_hardware_component_state.hpp"
#include "sura_bt/controller_switch_nodes.hpp"
#include "sura_bt/safety_execution.hpp"
#include "sura_msgs/srv/controller_interlock.hpp"
#include "sura_safety/diagnostics_monitor.hpp"
#include "sura_safety/safety_diagnostic_nodes.hpp"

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
  using List = controller_manager_msgs::srv::ListControllers;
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
  auto list_service = server_node->create_service<List>(
    "/robot_a/controller/controller_manager/list_controllers",
    [](const std::shared_ptr<List::Request>, std::shared_ptr<List::Response> response) {
      for (const auto & name : {"body_force", "depth_hold"}) {
        controller_manager_msgs::msg::ControllerState controller;
        controller.name = name;
        controller.state = "inactive";
        response->controller.push_back(controller);
      }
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

TEST_F(SafetyControllerGuardTest, OncePerFaultRetriesAndRearmsOnlyAfterOk)
{
  using Switch = controller_manager_msgs::srv::SwitchController;
  using List = controller_manager_msgs::srv::ListControllers;
  using Array = diagnostic_msgs::msg::DiagnosticArray;
  using Status = diagnostic_msgs::msg::DiagnosticStatus;
  std::atomic<int> requests{0};
  auto service = server_node->create_service<Switch>(
    "/robot_a/controller/arbitrator/switch_controller",
    [&requests](const std::shared_ptr<Switch::Request>,
      std::shared_ptr<Switch::Response> response) {
      response->ok = ++requests != 1;  // First request fails; the next tick retries.
    });
  auto list_service = server_node->create_service<List>(
    "/robot_a/controller/controller_manager/list_controllers",
    [&requests](const std::shared_ptr<List::Request>, std::shared_ptr<List::Response> response) {
      for (const auto & name : {"body_force", "depth_hold"}) {
        controller_manager_msgs::msg::ControllerState controller;
        controller.name = name;
        controller.state = requests.load() == 1 ? "active" : "inactive";
        response->controller.push_back(controller);
      }
    });
  auto publisher = client_node->create_publisher<Array>("/test_safety_guard_diagnostics", 10);
  auto publish = [&](unsigned char level) {
    Array message;
    Status status;
    status.name = "/robot_a/Navigation/FastLIO/EffectivePoints";
    status.level = level;
    message.status.push_back(status);
    for (int i = 0; i < 10; ++i) {
      publisher->publish(message);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      rclcpp::spin_some(client_node);
    }
  };

  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::OncePerFault>("OncePerFault");
  factory.registerNodeType<sura_bt::DeactivateControllers>("DeactivateControllers");
  auto tree = factory.createTreeFromText(
    "<root><BehaviorTree ID=\"Test\">"
    "<OncePerFault diagnostic=\"Navigation/FastLIO/EffectivePoints\">"
    "<DeactivateControllers robot_namespace=\"robot_a\" controllers=\"all\"/>"
    "</OncePerFault></BehaviorTree></root>", blackboard);

  publish(Status::WARN);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests.load(), 2);

  publish(Status::ERROR);
  publish(Status::WARN);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests.load(), 2);

  publish(Status::OK);  // The decorator is not ticked during this recovery.
  publish(Status::WARN);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests.load(), 3);
}

TEST_F(SafetyControllerGuardTest, SafetySequenceKeepsFaultActiveAndCompletesEachOncePerFaultAction)
{
  using Array = diagnostic_msgs::msg::DiagnosticArray;
  using Status = diagnostic_msgs::msg::DiagnosticStatus;
  auto publisher = client_node->create_publisher<Array>("/test_safety_guard_diagnostics", 10);
  auto publish = [&](unsigned char level) {
    Array message;
    Status status;
    status.name = "/robot_a/Sensors/Battery";
    status.level = level;
    message.status.push_back(status);
    for (int i = 0; i < 10; ++i) {
      publisher->publish(message);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      rclcpp::spin_some(client_node);
    }
  };
  bool fault = true;
  bool deactivate_ok = false;
  int surface_ticks = 0;
  int deactivate_ticks = 0;
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::SafetySequence>("SafetySequence");
  factory.registerNodeType<sura_bt::OncePerFault>("OncePerFault");
  factory.registerSimpleCondition("BatteryFault", [&](BT::TreeNode &) {
    return fault ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });
  factory.registerSimpleAction("Surface", [&](BT::TreeNode &) {
    ++surface_ticks;
    return BT::NodeStatus::SUCCESS;
  });
  factory.registerSimpleAction("Deactivate", [&](BT::TreeNode &) {
    ++deactivate_ticks;
    return deactivate_ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });
  auto tree = factory.createTreeFromText(
    "<root><BehaviorTree ID=\"Test\"><SafetySequence><BatteryFault/>"
    "<OncePerFault diagnostic=\"Sensors/Battery\"><Surface/></OncePerFault>"
    "<OncePerFault diagnostic=\"Sensors/Battery\"><Deactivate/></OncePerFault>"
    "</SafetySequence></BehaviorTree></root>", blackboard);

  publish(Status::ERROR);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(surface_ticks, 1);
  EXPECT_EQ(deactivate_ticks, 2);
  deactivate_ok = true;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(surface_ticks, 1);
  EXPECT_EQ(deactivate_ticks, 3);

  fault = false;
  publish(Status::OK);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  fault = true;
  publish(Status::ERROR);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(surface_ticks, 2);
  EXPECT_EQ(deactivate_ticks, 4);
}

TEST_F(SafetyControllerGuardTest, BlueBoatSafetyTreeLoadsWithVisiblePriorityAndPolicy)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_safety::SafetyCriticalError>("SafetyCriticalError");
  factory.registerNodeType<sura_safety::SafetyWarning>("SafetyWarning");
  factory.registerNodeType<sura_safety::SafetyOk>("SafetyOk");
  factory.registerNodeType<sura_safety::UpdateMissionControlFromSafety>(
    "UpdateMissionControlFromSafety");
  factory.registerNodeType<sura_bt::OncePerFault>("OncePerFault");
  factory.registerNodeType<sura_bt::DeactivateControllers>("DeactivateControllers");
  factory.registerNodeType<sura_bt::ControllersInterlock>("ControllersInterlock");
  blackboard->set("robot_namespace", std::string("robot_a"));
  const auto source_root = std::filesystem::path(__FILE__).parent_path().parent_path().parent_path();
  const auto file = source_root / "sura_safety/trees/blueboat_safety_branch.xml";
  auto tree = factory.createTreeFromFile(file.string(), blackboard);
  EXPECT_EQ(tree.rootNode()->registrationName(), "ReactiveFallback");
}

TEST_F(SafetyControllerGuardTest, ReactiveSafetyBranchLocksOnlyAfterDeactivationAndReleasesOnExit)
{
  using Switch = controller_manager_msgs::srv::SwitchController;
  using List = controller_manager_msgs::srv::ListControllers;
  using Interlock = sura_msgs::srv::ControllerInterlock;
  using Array = diagnostic_msgs::msg::DiagnosticArray;
  using Status = diagnostic_msgs::msg::DiagnosticStatus;
  std::atomic<int> deactivation_requests{0};
  std::atomic<int> lock_requests{0};
  std::atomic<int> unlock_requests{0};
  auto switch_service = server_node->create_service<Switch>(
    "/robot_a/controller/arbitrator/switch_controller",
    [&](const std::shared_ptr<Switch::Request>, std::shared_ptr<Switch::Response> response) {
      response->ok = ++deactivation_requests > 1;
    });
  auto interlock_service = server_node->create_service<Interlock>(
    "/robot_a/controller/arbitrator/controller_interlock",
    [&](const std::shared_ptr<Interlock::Request> request,
      std::shared_ptr<Interlock::Response> response) {
      if (request->enabled) {++lock_requests;}
      else {++unlock_requests;}
      response->success = true;
    });
  auto list_service = server_node->create_service<List>(
    "/robot_a/controller/controller_manager/list_controllers",
    [&deactivation_requests](const std::shared_ptr<List::Request>, std::shared_ptr<List::Response> response) {
      for (const auto & name : {"body_force", "depth_hold"}) {
        controller_manager_msgs::msg::ControllerState controller;
        controller.name = name;
        controller.state = deactivation_requests.load() == 1 ? "active" : "inactive";
        response->controller.push_back(controller);
      }
    });
  auto publisher = client_node->create_publisher<Array>("/test_safety_guard_diagnostics", 10);
  auto publish = [&](unsigned char level) {
    Array message;
    Status status;
    status.name = "/robot_a/Navigation/Frequency";
    status.level = level;
    message.status.push_back(status);
    for (int i = 0; i < 10; ++i) {
      publisher->publish(message);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      rclcpp::spin_some(client_node);
    }
  };
  bool high_fault = false;
  bool low_fault = true;
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::OncePerFault>("OncePerFault");
  factory.registerNodeType<sura_bt::DeactivateControllers>("DeactivateControllers");
  factory.registerNodeType<sura_bt::ControllersInterlock>("ControllersInterlock");
  factory.registerSimpleCondition("HigherFault", [&](BT::TreeNode &) {
    return high_fault ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });
  factory.registerSimpleCondition("LowerFault", [&](BT::TreeNode &) {
    return low_fault ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });
  auto tree = factory.createTreeFromText(
    "<root><BehaviorTree ID=\"Test\"><ReactiveFallback>"
    "<ReactiveSequence><HigherFault/><AlwaysSuccess/></ReactiveSequence>"
    "<ReactiveSequence><LowerFault/>"
    "<OncePerFault diagnostic=\"Navigation/Frequency\">"
    "<DeactivateControllers robot_namespace=\"robot_a\" controllers=\"all\"/>"
    "</OncePerFault>"
    "<ControllersInterlock robot_namespace=\"robot_a\" "
    "reason=\"low_fault\" controllers=\"body_force,depth_hold\"/>"
    "</ReactiveSequence><AlwaysSuccess/></ReactiveFallback></BehaviorTree></root>", blackboard);

  publish(Status::ERROR);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);  // First deactivation fails.
  EXPECT_EQ(deactivation_requests.load(), 1);
  EXPECT_EQ(lock_requests.load(), 0);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(deactivation_requests.load(), 2);
  EXPECT_EQ(lock_requests.load(), 1);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(deactivation_requests.load(), 2);  // OncePerFault skips the completed action.

  high_fault = true;  // A higher-priority branch preempts and unlocks this one.
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(unlock_requests.load(), 1);
  high_fault = false;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(deactivation_requests.load(), 2);
  EXPECT_EQ(lock_requests.load(), 2);

  low_fault = false;
  publish(Status::OK);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(unlock_requests.load(), 2);
  low_fault = true;
  publish(Status::ERROR);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(deactivation_requests.load(), 3);  // Rearmed after OK.
}

TEST_F(SafetyControllerGuardTest, OnceFalseRepeatsDeactivation)
{
  using Switch = controller_manager_msgs::srv::SwitchController;
  using List = controller_manager_msgs::srv::ListControllers;
  std::atomic<int> requests{0};
  auto service = server_node->create_service<Switch>(
    "/robot_a/controller/arbitrator/switch_controller",
    [&requests](const std::shared_ptr<Switch::Request>,
      std::shared_ptr<Switch::Response> response) {
      ++requests;
      response->ok = true;
    });
  auto list_service = server_node->create_service<List>(
    "/robot_a/controller/controller_manager/list_controllers",
    [](const std::shared_ptr<List::Request>, std::shared_ptr<List::Response> response) {
      for (const auto & name : {"body_force", "depth_hold"}) {
        controller_manager_msgs::msg::ControllerState controller;
        controller.name = name;
        controller.state = "inactive";
        response->controller.push_back(controller);
      }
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
      for (const auto & name : {"body_force", "depth_hold"}) {
        controller_manager_msgs::msg::ControllerState controller;
        controller.name = name;
        controller.state = "inactive";
        response->controller.push_back(controller);
      }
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
  EXPECT_EQ(state_checks.load(), 1);
  EXPECT_EQ(deactivations.load(), 1);
}

TEST_F(SafetyControllerGuardTest, DeactivationRequiresAllRequestedControllersInactive)
{
  using Switch = controller_manager_msgs::srv::SwitchController;
  using List = controller_manager_msgs::srv::ListControllers;
  std::atomic<int> state{0};  // 0: inactive, 1: active, 2: missing, 3: unconfigured.
  std::atomic<bool> switch_ok{false};
  std::atomic<int> checks{0};
  auto switch_service = server_node->create_service<Switch>(
    "/robot_a/controller/arbitrator/switch_controller",
    [&switch_ok](const std::shared_ptr<Switch::Request>, std::shared_ptr<Switch::Response> response) {
      response->ok = switch_ok.load();
    });
  auto list_service = server_node->create_service<List>(
    "/robot_a/controller/controller_manager/list_controllers",
    [&](const std::shared_ptr<List::Request>, std::shared_ptr<List::Response> response) {
      ++checks;
      controller_manager_msgs::msg::ControllerState first;
      first.name = "body_force";
      first.state = "inactive";
      response->controller.push_back(first);
      if (state.load() != 2) {
        controller_manager_msgs::msg::ControllerState second;
        second.name = "depth_hold";
        second.state = state.load() == 1 ? "active" : state.load() == 3 ? "unconfigured" : "inactive";
        response->controller.push_back(second);
      }
      controller_manager_msgs::msg::ControllerState broadcaster;
      broadcaster.name = "joint_state_broadcaster";
      broadcaster.state = "active";
      response->controller.push_back(broadcaster);
    });
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::DeactivateControllers>("DeactivateControllers");
  auto tree = factory.createTreeFromText(
    "<root><BehaviorTree ID=\"Test\">"
    "<DeactivateControllers robot_namespace=\"robot_a\" controllers=\"all\"/>"
    "</BehaviorTree></root>", blackboard);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  state = 1;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  state = 2;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  state = 3;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  switch_ok = true;
  state = 1;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  state = 0;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(checks.load(), 6);
}

TEST_F(SafetyControllerGuardTest, DeactivatesThrustersOncePerBatteryIncident)
{
  using SetState = controller_manager_msgs::srv::SetHardwareComponentState;
  using Array = diagnostic_msgs::msg::DiagnosticArray;
  using Status = diagnostic_msgs::msg::DiagnosticStatus;
  std::atomic<int> requests{0};
  auto service = server_node->create_service<SetState>(
    "/robot_a/controller/controller_manager/set_hardware_component_state",
    [&requests](const std::shared_ptr<SetState::Request> request,
      std::shared_ptr<SetState::Response> response) {
      EXPECT_EQ(request->name, "robot_a_thrusters");
      ++requests;
      response->ok = true;
    });
  auto publisher = client_node->create_publisher<Array>("/test_safety_guard_diagnostics", 10);
  auto publish = [&](unsigned char level) {
    Array message;
    Status status;
    status.name = "/robot_a/Sensors/Battery";
    status.level = level;
    message.status.push_back(status);
    for (int i = 0; i < 10; ++i) {
      publisher->publish(message);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      rclcpp::spin_some(client_node);
    }
  };
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::OncePerFault>("OncePerFault");
  factory.registerNodeType<sura_bt::DeactivateSystem>("DeactivateSystem");
  auto tree = factory.createTreeFromText(
    "<root main_tree_to_execute=\"Test\"><BehaviorTree ID=\"Test\">"
    "<OncePerFault diagnostic=\"Sensors/Battery\">"
    "<DeactivateSystem robot_namespace=\"robot_a\" system=\"thrusters\" "
    "cooldown_sec=\"0.01\"/>"
    "</OncePerFault></BehaviorTree></root>", blackboard);
  publish(Status::ERROR);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests.load(), 1);
  publish(Status::OK);
  publish(Status::ERROR);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests.load(), 2);
}

TEST_F(SafetyControllerGuardTest, InterlockRejectsEmptyControllerSet)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::SetControllerInterlock>("SetControllerInterlock");
  auto empty = factory.createTreeFromText(
    "<root><BehaviorTree ID=\"Test\">"
    "<SetControllerInterlock robot_namespace=\"robot_a\" enabled=\"true\" "
    "reason=\"test\" controllers=\"\"/>"
    "</BehaviorTree></root>", blackboard);
  EXPECT_EQ(empty.tickRoot(), BT::NodeStatus::FAILURE);

  blackboard->set("switchable_controllers", std::vector<std::string>{});
  auto no_switchable = factory.createTreeFromText(
    "<root><BehaviorTree ID=\"NoSwitchable\">"
    "<SetControllerInterlock robot_namespace=\"robot_a\" enabled=\"true\" "
    "reason=\"test\" controllers=\"all\"/>"
    "</BehaviorTree></root>", blackboard);
  EXPECT_EQ(no_switchable.tickRoot(), BT::NodeStatus::FAILURE);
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
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(requests, (std::vector<bool>{true}));
  publish(Status::OK);
  accept = false;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  accept = true;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests, (std::vector<bool>{true, false, false}));
  publish(Status::ERROR);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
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
    "controllers=\"all\" expected_state=\"ERROR\" release_only_on_ok=\"true\"/>"
    "</BehaviorTree></root>", blackboard);
  publish(Status::ERROR);
  ASSERT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(blocked, (std::vector<std::string>{"body_force", "depth_hold"}));
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  for (int state : {static_cast<int>(Status::STALE), -1, static_cast<int>(Status::WARN)}) {
    publish(state);
    EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
    EXPECT_EQ(requests, (std::vector<bool>{true}));
  }
  publish(Status::OK);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(blocked.empty());
  EXPECT_EQ(requests, (std::vector<bool>{true, false}));
  publish(Status::ERROR);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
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
    "diagnostic=\"Sensors/IMU\" expected_state=\"STALE\" reason=\"test_stale\" "
    "controllers=\"all\"/>"
    "</BehaviorTree></root>", blackboard);
  publish(Status::ERROR);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests, (std::vector<bool>{false}));
  publish(Status::STALE);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(requests, (std::vector<bool>{false, true}));
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(requests, (std::vector<bool>{false, true}));
  std::this_thread::sleep_for(std::chrono::milliseconds(1100));
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(requests, (std::vector<bool>{false, true, true}));
  publish(Status::OK);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(requests, (std::vector<bool>{false, true, true, false}));
}
