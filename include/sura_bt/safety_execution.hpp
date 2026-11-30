#pragma once

#include <sstream>
#include "behaviortree_cpp_v3/control_node.h"
#include "sura_safety/diagnostics_monitor.hpp"

namespace sura_bt
{
// Internal runner maintenance: tick every entry, with no fleet state aggregation.
class SafetyMaintenance : public BT::ControlNode
{
public:
  SafetyMaintenance(const std::string & name, const BT::NodeConfiguration & config)
  : BT::ControlNode(name, config) {}
  static BT::PortsList providedPorts() {return {};}
  static const char * main_description() {return "Internal safety configuration updates.";}
  BT::NodeStatus tick() override
  {
    bool failed = false;
    for (auto * child : children_nodes_) {
      failed |= child->executeTick() == BT::NodeStatus::FAILURE;
    }
    return failed ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
  }
};

// Reactive condition + response, with retries built into the sequence itself.
class SafetySequence : public BT::ControlNode
{
public:
  SafetySequence(const std::string & name, const BT::NodeConfiguration & config)
  : BT::ControlNode(name, config) {}
  static BT::PortsList providedPorts()
  {return {BT::InputPort<bool>("once", false, "Complete the response once per fault episode.")};}
  static const char * main_description()
  {return "Reactive safety sequence: condition first; failed responses retry next tick without losing priority.";}
  BT::NodeStatus tick() override
  {
    if (childrenCount() < 2) {
      throw BT::RuntimeError("SafetySequence needs a condition and a response");
    }
    const auto condition = children_nodes_[0]->executeTick();
    if (condition != BT::NodeStatus::SUCCESS) {
      haltChildren();
      next_action_ = 1;
      return condition;
    }
    const bool once = getInput<bool>("once").value();
    if (once) {
      // A higher-priority case may have prevented this branch from observing OK.
      // The diagnostic subscription still records that recovery independently.
      const auto diagnostic = children_nodes_[0]->getInput<std::string>("diagnostic");
      std::shared_ptr<sura_safety::DiagnosticsMonitor> monitor;
      if (config().blackboard->get("diagnostics_monitor", monitor) && monitor) {
        uint64_t recovery = 0;
        if (diagnostic) {recovery = monitor->stateVersion(diagnostic.value());}
        else {
          const auto diagnostics = children_nodes_[0]->getInput<std::string>("diagnostics");
          if (diagnostics) {
            std::stringstream stream(diagnostics.value());
            std::string source;
            while (std::getline(stream, source, ',')) {
              const auto first = source.find_first_not_of(" \t\r\n");
              if (first != std::string::npos) {
                recovery += monitor->recoveryCount(source.substr(
                  first, source.find_last_not_of(" \t\r\n") - first + 1));
              }
            }
          }
        }
        if (recovery != last_recovery_) {next_action_ = 1; last_recovery_ = recovery;}
      }
    }
    for (std::size_t i = once ? next_action_ : 1; i < childrenCount(); ++i) {
      const auto result = children_nodes_[i]->executeTick();
      if (result != BT::NodeStatus::SUCCESS) {
        for (std::size_t j = i + 1; j < childrenCount(); ++j) {haltChild(j);}
        return BT::NodeStatus::RUNNING;
      }
      if (once) {next_action_ = i + 1;}
    }
    return BT::NodeStatus::SUCCESS;
  }
private:
  std::size_t next_action_{1};
  uint64_t last_recovery_{0};
};
}  // namespace sura_bt
