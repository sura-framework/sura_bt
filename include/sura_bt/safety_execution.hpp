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
#include <memory>
#include <string>
#include "behaviortree_cpp_v3/control_node.h"
#include "behaviortree_cpp_v3/decorator_node.h"
#include "sura_safety/diagnostics_monitor.hpp"

namespace sura_bt
{
// Internal runner maintenance: tick every entry, with no fleet state aggregation.
class SafetyMaintenance : public BT::ControlNode
{
public:
  SafetyMaintenance(const std::string & name, const BT::NodeConfiguration & config)
  : BT::ControlNode(name, config) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<bool>("keep_running", false, "Stay RUNNING while any child is RUNNING.")};}
  static const char * main_description() {return "Internal safety configuration updates.";}
  BT::NodeStatus tick() override
  {
    bool failed = false;
    bool running = false;
    for (auto * child : children_nodes_) {
      const auto result = child->executeTick();
      failed |= result == BT::NodeStatus::FAILURE;
      running |= result == BT::NodeStatus::RUNNING;
    }
    if (getInput<bool>("keep_running").value()) {
      return running ? BT::NodeStatus::RUNNING : BT::NodeStatus::SUCCESS;
    }
    return failed ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
  }
};

// Wrap an action under a fault condition; rearm it only after diagnostic OK.
class OncePerFault : public BT::DecoratorNode
{
public:
  OncePerFault(const std::string & name, const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config) {}
  static BT::PortsList providedPorts()
  {return {BT::InputPort<std::string>("diagnostic", "Diagnostic that rearms this action on OK.")};}
  static const char * main_description()
  {return "Run the child until success; keep retrying while RUNNING and rearm after diagnostic OK.";}
  BT::NodeStatus tick() override
  {
    const auto diagnostic = getInput<std::string>("diagnostic");
    if (!diagnostic || diagnostic.value().empty()) {
      throw BT::RuntimeError("OncePerFault requires a diagnostic");
    }
    std::shared_ptr<sura_safety::DiagnosticsMonitor> monitor;
    if (!config().blackboard->get("diagnostics_monitor", monitor) || !monitor) {
      throw BT::RuntimeError("OncePerFault requires diagnostics_monitor");
    }
    const auto ok_count = monitor->okCount(diagnostic.value());
    if (ok_count != last_ok_count_) {
      completed_ = false;
      last_ok_count_ = ok_count;
      resetChild();
    }
    if (completed_) {return BT::NodeStatus::SUCCESS;}
    const auto result = child_node_->executeTick();
    if (result != BT::NodeStatus::RUNNING) {resetChild();}
    if (result == BT::NodeStatus::SUCCESS) {completed_ = true;}
    return result == BT::NodeStatus::FAILURE ? BT::NodeStatus::RUNNING : result;
  }
private:
  uint64_t last_ok_count_{0};
  bool completed_{false};
};

// Reactive condition + response, with retries built into the sequence itself.
class SafetySequence : public BT::ControlNode
{
public:
  SafetySequence(const std::string & name, const BT::NodeConfiguration & config)
  : BT::ControlNode(name, config) {}
  static BT::PortsList providedPorts()
  {return {
      BT::InputPort<bool>("maintain_last_child", false,
        "Tick the final response during a fault and recovery.")
    };}
  static const char * main_description()
  {return "Reactive safety sequence: condition first; failed responses retry next tick without losing priority.";}
  BT::NodeStatus tick() override
  {
    if (childrenCount() < 2) {
      throw BT::RuntimeError("SafetySequence needs a condition and a response");
    }
    const bool maintain_last_child = getInput<bool>("maintain_last_child").value();
    const auto condition = children_nodes_[0]->executeTick();
    if (condition != BT::NodeStatus::SUCCESS) {
      const auto maintained = maintain_last_child ?
        children_nodes_.back()->executeTick() : BT::NodeStatus::SUCCESS;
      if (maintained == BT::NodeStatus::RUNNING ||
        maintained == BT::NodeStatus::FAILURE)
      {
        return BT::NodeStatus::RUNNING;
      }
      haltChildren();
      return condition;
    }
    for (std::size_t i = 1; i < childrenCount(); ++i) {
      const auto result = children_nodes_[i]->executeTick();
      if (result != BT::NodeStatus::SUCCESS) {
        if (maintain_last_child && i + 1 < childrenCount() - 1) {
          children_nodes_.back()->executeTick();
        }
        for (std::size_t j = i + 1; j < childrenCount() - (maintain_last_child ? 1 : 0); ++j) {
          haltChild(j);
        }
        return BT::NodeStatus::RUNNING;
      }
    }
    return BT::NodeStatus::SUCCESS;
  }
};
}  // namespace sura_bt
