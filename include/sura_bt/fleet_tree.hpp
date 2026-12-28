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
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"

namespace sura_bt
{

std::vector<std::string> parseRobotNamespaces(const std::string & value);

std::vector<std::string> robotsFromDiagnostics(
  const diagnostic_msgs::msg::DiagnosticArray & diagnostics);

std::string safetyTreeId(const std::string & robot_namespace);

std::string safetyMaintenanceXml(
  const std::string & file, const std::string & robot_namespace, bool interlocks);

std::string resolvedSafetyTreeXml(
  const std::string & file,
  const std::string & robot_namespace);

std::string renamedSafetyTreeXml(
  const std::string & file,
  const std::string & robot_namespace);

std::string checkpointedAutonomousTreeXml(const std::string & file);

std::string expandedFleetSafetyXml(
  const std::string & file,
  const std::vector<std::string> & robot_namespaces);

}  // namespace sura_bt
