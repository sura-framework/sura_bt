#include "gtest/gtest.h"
#include <fstream>
#include <filesystem>
#include "sura_bt/fleet_tree.hpp"

#include "behaviortree_cpp_v3/bt_factory.h"
#include "sura_bt/operation_mode_nodes.hpp"
#include "sura_bt/safety_execution.hpp"

namespace
{
int action_ticks = 0;

class RunningAction : public BT::StatefulActionNode
{
public:
  RunningAction(const std::string & name, const BT::NodeConfiguration & config)
  : BT::StatefulActionNode(name, config) {}

  static BT::PortsList providedPorts() {return {};}

  BT::NodeStatus onStart() override
  {
    ++action_ticks;
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    ++action_ticks;
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override {}
};
}  // namespace

TEST(MissionControlTest, WaitsOnPauseAndAskAndStopsOnFailure)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::MissionControl>("MissionControl");
  factory.registerNodeType<RunningAction>("RunningAction");
  auto blackboard = BT::Blackboard::create();
  blackboard->set("mission_control", std::string("running"));
  auto tree = factory.createTreeFromText(
    "<root main_tree_to_execute=\"Test\"><BehaviorTree ID=\"Test\">"
    "<MissionControl><RunningAction/></MissionControl>"
    "</BehaviorTree></root>", blackboard);

  action_ticks = 0;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(action_ticks, 1);

  blackboard->set("mission_control", std::string("pause"));
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(action_ticks, 1);

  blackboard->set("mission_control", std::string("ask"));
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(action_ticks, 1);

  blackboard->set("mission_control", std::string("running"));
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(action_ticks, 2);

  blackboard->set("mission_control", std::string("failed"));
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(action_ticks, 2);
}

TEST(MissionControlTest, FleetSafetyPreservesTerminalStateAndResumesFromSafetyPause)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::ReactiveParallel>("ReactiveParallel");
  factory.registerNodeType<sura_bt::VariableSet>("VariableSet");
  auto blackboard = BT::Blackboard::create();
  blackboard->set("robot_namespaces", std::string("robot_a,robot_b"));
  blackboard->set("mission_control_robot_a", std::string("running"));
  blackboard->set("mission_control_robot_b", std::string("running"));
  blackboard->set("mission_control", std::string("complete"));
  auto tree = factory.createTreeFromText(
    "<root main_tree_to_execute=\"Test\"><BehaviorTree ID=\"Test\">"
    "<ReactiveParallel><VariableSet key=\"dummy_a\" value=\"x\"/>"
    "<VariableSet key=\"dummy_b\" value=\"x\"/></ReactiveParallel>"
    "</BehaviorTree></root>", blackboard);

  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "complete");

  blackboard->set("mission_control_robot_b", std::string("pause"));
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "pause");
  blackboard->set("mission_control_robot_b", std::string("running"));
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "running");

  blackboard->set("mission_control", std::string("failed"));
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "failed");
}

TEST(SafetyPriorityTest, FailedResponseKeepsPriorityAndRecoveryAllowsNextBranch)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::SafetySequence>("SafetySequence");
  bool high = true;
  int low_ticks = 0;
  factory.registerSimpleCondition("SafetyError", [&](BT::TreeNode &) {
    return high ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });
  factory.registerSimpleAction("FailedResponse", [](BT::TreeNode &) {
    return BT::NodeStatus::FAILURE;
  });
  factory.registerSimpleAction("LowResponse", [&](BT::TreeNode &) {
    ++low_ticks;
    return BT::NodeStatus::SUCCESS;
  });
  auto tree = factory.createTreeFromText(
    "<root><BehaviorTree ID=\"Test\"><ReactiveFallback>"
    "<SafetySequence><SafetyError/><FailedResponse/></SafetySequence>"
    "<LowResponse/></ReactiveFallback></BehaviorTree></root>");
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(low_ticks, 0);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(low_ticks, 0);
  high = false;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(low_ticks, 1);
}

TEST(SafetyPriorityTest, HigherPriorityPreemptsRunningResponse)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::SafetySequence>("SafetySequence");
  factory.registerNodeType<RunningAction>("RunningAction");
  bool high = false;
  factory.registerSimpleCondition("SafetyError", [&](BT::TreeNode &) {
    return high ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });
  auto tree = factory.createTreeFromText(
    "<root><BehaviorTree ID=\"Test\"><ReactiveFallback>"
    "<SafetySequence><SafetyError/><AlwaysSuccess/></SafetySequence>"
    "<RunningAction/></ReactiveFallback></BehaviorTree></root>");
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  high = true;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tree.nodes.back()->status(), BT::NodeStatus::IDLE);
}

TEST(SafetyConfigurationTest, MaintenanceIsLoadedButNotPublishedInResponseTree)
{
  const auto path = std::filesystem::temp_directory_path() / "sura_safety_config_test.xml";
  {
    std::ofstream out(path);
    out << "<root><BehaviorTree ID=\"SafetyBranch\"><ReactiveFallback>"
      "<SafetyOk/></ReactiveFallback></BehaviorTree><SafetyConfiguration>"
      "<DiagnosticControllerInterlock robot_namespace=\"{robot_namespace}\" "
      "diagnostic=\"Sensors/IMU\" reason=\"imu\" controllers=\"all\"/>"
      "<UpdateMissionControlFromSafety critical_diagnostics=\"Sensors/IMU\"/>"
      "</SafetyConfiguration></root>";
  }
  const auto response = sura_bt::resolvedSafetyTreeXml(path.string(), "robot_a");
  EXPECT_EQ(response.find("DiagnosticControllerInterlock"), std::string::npos);
  EXPECT_EQ(response.find("SafetyConfiguration"), std::string::npos);
  const auto interlocks = sura_bt::safetyMaintenanceXml(path.string(), "robot_a", true);
  EXPECT_NE(interlocks.find("DiagnosticControllerInterlock"), std::string::npos);
  EXPECT_NE(interlocks.find("robot_namespace=\"robot_a\""), std::string::npos);
  EXPECT_EQ(interlocks.find("UpdateMissionControlFromSafety"), std::string::npos);
  const auto policies = sura_bt::safetyMaintenanceXml(path.string(), "robot_a", false);
  EXPECT_NE(policies.find("UpdateMissionControlFromSafety"), std::string::npos);
  EXPECT_EQ(policies.find("DiagnosticControllerInterlock"), std::string::npos);
  {
    std::ofstream out(path);
    out << "<root><BehaviorTree ID=\"SafetyBranch\"><SafetyOk/>"
      "</BehaviorTree></root>";
  }
  EXPECT_TRUE(sura_bt::safetyMaintenanceXml(path.string(), "robot_a", true).empty());
  EXPECT_TRUE(sura_bt::safetyMaintenanceXml(path.string(), "robot_a", false).empty());
  std::filesystem::remove(path);
}

TEST(SafetyPriorityTest, InterlockReleaseFailureKeepsBranchRunning)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::SafetySequence>("SafetySequence");
  bool interlock_ok = false;
  int release_attempts = 0;
  factory.registerSimpleCondition("NoFault", [](BT::TreeNode &) {
    return BT::NodeStatus::FAILURE;
  });
  factory.registerSimpleAction("Response", [](BT::TreeNode &) {
    return BT::NodeStatus::SUCCESS;
  });
  factory.registerSimpleAction("Interlock", [&](BT::TreeNode &) {
    ++release_attempts;
    return interlock_ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });
  auto tree = factory.createTreeFromText(
    "<root><BehaviorTree ID=\"Test\">"
    "<SafetySequence maintain_last_child=\"true\">"
    "<NoFault/><Response/><Interlock/>"
    "</SafetySequence></BehaviorTree></root>");
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(release_attempts, 2);
  interlock_ok = true;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(release_attempts, 3);
}

TEST(SafetyPriorityTest, ResponseRepeatsWhileFaultIsActive)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<sura_bt::SafetySequence>("SafetySequence");
  bool error = true;
  int response_ticks = 0;
  factory.registerSimpleCondition("Error", [&](BT::TreeNode &) {
    return error ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });
  factory.registerSimpleAction("Response", [&](BT::TreeNode &) {
    ++response_ticks;
    return BT::NodeStatus::SUCCESS;
  });
  auto tree = factory.createTreeFromText(
    "<root><BehaviorTree ID=\"Test\"><SafetySequence>"
    "<Error/><Response/></SafetySequence></BehaviorTree></root>");
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(response_ticks, 2);
  error = false;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(response_ticks, 2);
  error = true;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(response_ticks, 3);
}
