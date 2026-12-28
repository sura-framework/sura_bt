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

#include <string>

#include "behaviortree_cpp_v3/condition_node.h"
#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/control_node.h"
#include "behaviortree_cpp_v3/decorator_node.h"

namespace sura_bt
{

class TeleopRequested : public BT::ConditionNode
{
public:
  TeleopRequested(
    const std::string & name,
    const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  static const char * main_description();

  BT::NodeStatus tick() override;
};

class AutonomousRequested : public BT::ConditionNode
{
public:
  AutonomousRequested(
    const std::string & name,
    const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  static const char * main_description();

  BT::NodeStatus tick() override;
};

class VariableSet : public BT::SyncActionNode
{
public:
  VariableSet(
    const std::string & name,
    const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  static const char * main_description();

  BT::NodeStatus tick() override;
};

class VariableIs : public BT::ConditionNode
{
public:
  VariableIs(
    const std::string & name,
    const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  static const char * main_description();

  BT::NodeStatus tick() override;
};

class VariableIsNot : public BT::ConditionNode
{
public:
  VariableIsNot(
    const std::string & name,
    const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  static const char * main_description();

  BT::NodeStatus tick() override;
};

class ReactiveParallel : public BT::ControlNode
{
public:
  ReactiveParallel(
    const std::string & name,
    const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  static const char * main_description();

private:
  BT::NodeStatus tick() override;
  bool fleet_safety_paused_{false};
};

class MissionCheckpoint : public BT::DecoratorNode
{
public:
  MissionCheckpoint(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  static const char * main_description();
  BT::NodeStatus tick() override;
};

class MissionControl : public BT::ControlNode
{
public:
  MissionControl(
    const std::string & name,
    const BT::NodeConfiguration & config);

  void halt() override;

  static BT::PortsList providedPorts();
  static const char * main_description();

private:
  BT::NodeStatus tick() override;

  size_t current_child_idx_{0};
};

class MissionCompleted : public BT::StatefulActionNode
{
public:
  MissionCompleted(
    const std::string & name,
    const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  static const char * main_description();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  bool isCompleted() const;
};

class TeleopSession : public BT::StatefulActionNode
{
public:
  TeleopSession(
    const std::string & name,
    const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  static const char * main_description();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;
};

}  // namespace sura_bt
