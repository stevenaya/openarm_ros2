// Copyright 2025 Enactic, Inc.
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

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

#include "hardware_interface/hardware_info.hpp"

namespace openarm_hardware {

inline std::vector<std::string> joint_names_by_motor_id(
    const std::vector<hardware_interface::ComponentInfo>& joints,
    const std::vector<uint32_t>& motor_ids) {
  if (joints.size() != motor_ids.size())
    throw std::invalid_argument(
        "Joint count does not match the configured motors");
  std::vector<std::string> names(motor_ids.size());
  std::unordered_set<std::string> seen;
  for (const auto& joint : joints) {
    const auto field = joint.parameters.find("motor_id");
    if (field == joint.parameters.end())
      throw std::invalid_argument("Missing motor_id on joint " + joint.name);
    const auto& value = field->second;
    uint32_t id = 0;
    const auto parsed =
        std::from_chars(value.data(), value.data() + value.size(), id);
    const auto motor = std::find(motor_ids.begin(), motor_ids.end(), id);
    if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size() ||
        motor == motor_ids.end())
      throw std::invalid_argument("Invalid motor_id on joint " + joint.name);
    auto& name = names[std::distance(motor_ids.begin(), motor)];
    if (!name.empty() || joint.name.empty() || !seen.insert(joint.name).second)
      throw std::invalid_argument("Duplicate motor_id or joint name: " +
                                  joint.name);
    name = joint.name;
  }
  return names;
}

}  // namespace openarm_hardware
