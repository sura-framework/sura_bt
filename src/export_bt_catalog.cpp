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

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/utils/demangle_util.h"
#include "nlohmann/json.hpp"
#include "sura_bt/register_nodes.hpp"

namespace
{

std::string nodeTypeName(const BT::NodeType type)
{
  switch (type)
  {
    case BT::NodeType::ACTION:
      return "Action";
    case BT::NodeType::CONDITION:
      return "Condition";
    case BT::NodeType::CONTROL:
      return "Control";
    case BT::NodeType::DECORATOR:
      return "Decorator";
    case BT::NodeType::SUBTREE:
      return "SubTree";
    case BT::NodeType::UNDEFINED:
      return "Undefined";
  }

  return "Unknown";
}

std::string portDirectionName(const BT::PortDirection direction)
{
  switch (direction)
  {
    case BT::PortDirection::INPUT:
      return "input";
    case BT::PortDirection::OUTPUT:
      return "output";
    case BT::PortDirection::INOUT:
      return "inout";
  }

  return "unknown";
}

nlohmann::json portToJson(
  const BT::PortInfo & port)
{
  nlohmann::json port_json;
  port_json["direction"] = portDirectionName(port.direction());
  port_json["type"] = BT::demangle(port.type());
  port_json["description"] = port.description();
  const bool accepts_input =
    port.direction() == BT::PortDirection::INPUT || port.direction() == BT::PortDirection::INOUT;
  port_json["required"] = accepts_input && port.defaultValue().empty();
  if (!port.defaultValue().empty()) {
    port_json["default"] = port.defaultValue();
  }
  return port_json;
}

nlohmann::json manifestToJson(const BT::TreeNodeManifest & manifest)
{
  nlohmann::json node_json;
  node_json["type"] = nodeTypeName(manifest.type);
  node_json["description"] = manifest.description;
  node_json["ports"] = nlohmann::json::object();

  std::vector<std::string> port_names;
  port_names.reserve(manifest.ports.size());
  for (const auto & port_it : manifest.ports)
  {
    port_names.push_back(port_it.first);
  }

  std::sort(port_names.begin(), port_names.end());

  for (const auto & port_name : port_names)
  {
    node_json["ports"][port_name] = portToJson(manifest.ports.at(port_name));
  }

  return node_json;
}

nlohmann::json buildCatalogJson(const BT::BehaviorTreeFactory & factory)
{
  nlohmann::json catalog;
  catalog["nodes"] = nlohmann::json::object();

  std::vector<std::string> node_ids;
  node_ids.reserve(factory.manifests().size());
  for (const auto & manifest_it : factory.manifests())
  {
    node_ids.push_back(manifest_it.first);
  }

  std::sort(node_ids.begin(), node_ids.end());

  for (const auto & node_id : node_ids)
  {
    const bool builtin = factory.builtinNodes().count(node_id) > 0;
    if (builtin || node_id == "MissionCheckpoint")
    {
      continue;
    }

    catalog["nodes"][node_id] =
      manifestToJson(factory.manifests().at(node_id));
    if (node_id == "DeactivateControllers") {
      // An empty optional string default is indistinguishable from no default
      // in the v3 PortInfo representation.
      auto & incident = catalog["nodes"][node_id]["ports"]["incident_diagnostic"];
      incident["required"] = false;
      incident["default"] = "";
    }
    if (node_id == "GoToPoseAction") {
      auto & z_port = catalog["nodes"][node_id]["ports"]["z"];
      z_port["required"] = false;
      z_port["required_for_family"] = {"underwater"};
    }
    if (node_id == "OrbitPointAction") {
      for (const auto & coordinate : {"center_x", "center_y", "center_z", "radius"}) {
        auto & port = catalog["nodes"][node_id]["ports"][coordinate];
        port["required"] = false;
        port["required_when"] = {{"use_planned_orbit", "false"}};
      }
    }
    if (node_id == "SetControllerInterlock") {
      auto & controllers = catalog["nodes"][node_id]["ports"]["controllers"];
      controllers["required"] = false;
      controllers["required_when"] = {{"enabled", "true"}};
    }
  }

  return catalog;
}

}  // namespace

int main(int argc, char ** argv)
{
  const std::string output_path =
    argc > 1 ? argv[1] : "tools/mission_generator/generated/bt_catalog.json";

  BT::BehaviorTreeFactory factory;
  sura_bt::registerNodes(factory);

  const auto catalog = buildCatalogJson(factory);

  const auto parent_path = std::filesystem::path(output_path).parent_path();
  if (!parent_path.empty())
  {
    std::filesystem::create_directories(parent_path);
  }

  std::ofstream output(output_path);
  if (!output)
  {
    std::cerr << "Failed to open output file: " << output_path << std::endl;
    return 1;
  }

  output << catalog.dump(2) << std::endl;

  std::cout << "BT catalog exported to: " << output_path << std::endl;
  std::cout << "Nodes exported: " << catalog["nodes"].size() << std::endl;

  return 0;
}
