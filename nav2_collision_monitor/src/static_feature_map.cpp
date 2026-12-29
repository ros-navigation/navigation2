// Copyright 2026 Navigation2 Contributors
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

#include "nav2_collision_monitor/static_feature_map.hpp"

#include <cmath>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "yaml-cpp/yaml.h"

namespace nav2_collision_monitor
{

StaticFeatureMap StaticFeatureMap::load(const std::string & path)
{
  const auto docs = YAML::LoadAllFromFile(path);
  if (docs.size() != 1 || !docs.front().IsMap()) {
    throw std::invalid_argument("Expected one static feature map");
  }
  const auto & root = docs.front();
  std::set<std::string> fields;
  StaticFeatureMap map;
  for (const auto & entry : root) {
    const auto key = entry.first.as<std::string>();
    if (!fields.insert(key).second) {
      throw std::invalid_argument("Duplicate field: " + key);
    }
    if (key == "frame_id") {
      map.frame_id = entry.second.as<std::string>();
    } else if (key == "poles") {
      map.poles = entry.second.as<std::vector<double>>();
    } else if (key == "segments") {
      map.segments = entry.second.as<std::vector<double>>();
    } else {
      throw std::invalid_argument("Unknown static feature field: " + key);
    }
  }
  if (!fields.count("frame_id") || !root["frame_id"].IsScalar()) {
    throw std::invalid_argument("Missing frame_id");
  }
  map.validate();
  return map;
}

void StaticFeatureMap::validate() const
{
  if (frame_id.empty() || frame_id.front() == '/' ||
    frame_id.find_first_of(" \t\r\n") != std::string::npos)
  {
    throw std::invalid_argument("Invalid fixed frame");
  }
  if (poles.empty() && segments.empty()) {
    throw std::invalid_argument("Expected at least one pole or segment");
  }
  if (poles.size() % 3 || segments.size() % 4) {
    throw std::invalid_argument("Expected pole triples and segment endpoint pairs");
  }
  for (size_t i = 0; i < poles.size(); i += 3) {
    if (!std::isfinite(poles[i]) || !std::isfinite(poles[i + 1]) ||
      !std::isfinite(poles[i + 2]) || poles[i + 2] <= 0.0)
    {
      throw std::invalid_argument("Expected finite pole coordinates and a positive radius");
    }
  }
  for (size_t i = 0; i < segments.size(); i += 4) {
    const double length = std::hypot(
      segments[i + 2] - segments[i], segments[i + 3] - segments[i + 1]);
    if (!std::isfinite(length) || length == 0.0) {
      throw std::invalid_argument("Expected finite, distinct segment endpoints");
    }
  }
}

std::string StaticFeatureMap::toYaml() const
{
  validate();
  YAML::Emitter out;
  out.SetDoublePrecision(15);
  out << YAML::BeginMap << YAML::Key << "frame_id" << YAML::Value << frame_id;
  out << YAML::Key << "poles" << YAML::Value << YAML::Flow << poles;
  out << YAML::Key << "segments" << YAML::Value << YAML::Flow << segments << YAML::EndMap;
  if (!out.good()) {
    throw std::runtime_error(out.GetLastError());
  }
  return std::string(out.c_str()) + "\n";
}

}  // namespace nav2_collision_monitor
