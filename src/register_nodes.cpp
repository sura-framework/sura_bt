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

#include "sura_bt/register_nodes.hpp"
#include "sura_bt/safety_execution.hpp"

#include <string>

#include "sura_bt/camera_nodes.hpp"
#include "sura_bt/avoid_obstacle.hpp"
#include "sura_bt/command_nodes.hpp"
#include "sura_bt/controller_switch_nodes.hpp"
#include "sura_bt/operation_mode_nodes.hpp"
#include "sura_bt/seafloor_anomaly_nodes.hpp"
#include "sura_bt/sura_actions_nodes.hpp"

namespace sura_bt
{
namespace
{

template<typename NodeT>
void registerNodeWithDescription(
  BT::BehaviorTreeFactory & factory,
  const std::string & node_id)
{
  factory.registerNodeType<NodeT>(node_id);
  factory.addDescriptionToManifest(node_id, NodeT::main_description());
}

}  // namespace

void registerNodes(BT::BehaviorTreeFactory & factory)
{
  registerNodeWithDescription<SendWrench>(
    factory, "SendWrench");

  registerNodeWithDescription<SendVelocity>(
    factory, "SendVelocity");

  registerNodeWithDescription<ComputeAreaRecoveryForce>(
    factory, "ComputeAreaRecoveryForce");

  registerNodeWithDescription<TakePhoto>(
    factory, "TakePhoto");

  registerNodeWithDescription<ActivateControllers>(
    factory, "ActivateControllers");

  registerNodeWithDescription<DeactivateControllers>(
    factory, "DeactivateControllers");

  registerNodeWithDescription<DeactivateSystem>(
    factory, "DeactivateSystem");

  registerNodeWithDescription<SetControllerInterlock>(
    factory, "SetControllerInterlock");
  registerNodeWithDescription<ControllersInterlock>(
    factory, "ControllersInterlock");
  registerNodeWithDescription<DiagnosticControllerInterlock>(
    factory, "DiagnosticControllerInterlock");

  registerNodeWithDescription<SurfaceAction>(
    factory, "SurfaceAction");

  registerNodeWithDescription<GoToPoseAction>(
    factory, "GoToPoseAction");

  registerNodeWithDescription<OrbitPointAction>(
    factory, "OrbitPointAction");

  registerNodeWithDescription<AvoidObstacle>(
    factory, "AvoidObstacle");

  registerNodeWithDescription<DetectSeafloorAnomalies>(
    factory, "DetectSeafloorAnomalies");


  registerNodeWithDescription<TeleopRequested>(
    factory, "TeleopRequested");

  registerNodeWithDescription<AutonomousRequested>(
    factory, "AutonomousRequested");

  registerNodeWithDescription<VariableSet>(
    factory, "VariableSet");

  registerNodeWithDescription<VariableIs>(
    factory, "VariableIs");

  registerNodeWithDescription<VariableIsNot>(
    factory, "VariableIsNot");

  registerNodeWithDescription<SafetySequence>(factory, "SafetySequence");
  registerNodeWithDescription<SafetyMaintenance>(factory, "SafetyMaintenance");
  registerNodeWithDescription<OncePerFault>(factory, "OncePerFault");

  registerNodeWithDescription<ReactiveParallel>(
    factory, "ReactiveParallel");

  registerNodeWithDescription<MissionCheckpoint>(
    factory, "MissionCheckpoint");

  registerNodeWithDescription<MissionControl>(
    factory, "MissionControl");

  registerNodeWithDescription<MissionCompleted>(
    factory, "MissionCompleted");

  registerNodeWithDescription<TeleopSession>(
    factory, "TeleopSession");
}

}  // namespace sura_bt
