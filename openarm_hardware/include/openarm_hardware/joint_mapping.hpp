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
#include <cmath>
#include <cstdint>
#include <iterator>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

#include "hardware_interface/hardware_info.hpp"

namespace openarm_hardware {

inline std::vector<std::string> joint_names_by_motor_id(
    const std::vector<hardware_interface::ComponentInfo>& joints,
    const std::vector<uint32_t>& arm_motor_ids,
    std::optional<uint32_t> gripper_motor_id) {
  auto motor_ids = arm_motor_ids;
  if (gripper_motor_id) motor_ids.push_back(*gripper_motor_id);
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

    const auto role = joint.parameters.find("motor_role");
    const bool is_gripper = role != joint.parameters.end();
    if (is_gripper && role->second != "gripper")
      throw std::invalid_argument("Invalid motor_role on joint " + joint.name);
    if (is_gripper && !gripper_motor_id)
      throw std::invalid_argument("Gripper motor is disabled for joint " +
                                  joint.name);
    if (gripper_motor_id && is_gripper != (id == *gripper_motor_id))
      throw std::invalid_argument(
          "Gripper motor_id and motor_role must match on joint " + joint.name);

    auto& name = names[std::distance(motor_ids.begin(), motor)];
    if (!name.empty() || joint.name.empty() || !seen.insert(joint.name).second)
      throw std::invalid_argument("Duplicate motor_id or joint name: " +
                                  joint.name);
    name = joint.name;
  }
  return names;
}

struct JointGainOverride {
  std::optional<double> kp;
  std::optional<double> kd;
};

inline std::optional<double> read_joint_gain(
    const hardware_interface::ComponentInfo& joint, const char* key) {
  const auto parameter = joint.parameters.find(key);
  if (parameter == joint.parameters.end()) {
    return std::nullopt;
  }

  const auto& value = parameter->second;
  double gain = 0.0;
  const auto parsed =
      std::from_chars(value.data(), value.data() + value.size(), gain);
  if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size() ||
      !std::isfinite(gain) || gain < 0.0) {
    throw std::invalid_argument(
        std::string("Expected a finite, non-negative ") + key + " for joint " +
        joint.name);
  }
  return gain;
}

inline std::vector<JointGainOverride> joint_gain_overrides_by_motor(
    const std::vector<hardware_interface::ComponentInfo>& joints,
    const std::vector<std::string>& joint_names) {
  std::vector<JointGainOverride> overrides(joint_names.size());
  for (const auto& joint : joints) {
    const JointGainOverride gains{read_joint_gain(joint, "kp"),
                                  read_joint_gain(joint, "kd")};
    if (!gains.kp && !gains.kd) {
      continue;
    }
    const auto motor =
        std::find(joint_names.begin(), joint_names.end(), joint.name);
    if (motor == joint_names.end()) {
      throw std::invalid_argument(
          "Gain override has no motor mapping for joint " + joint.name);
    }
    overrides[std::distance(joint_names.begin(), motor)] = gains;
  }
  return overrides;
}

}  // namespace openarm_hardware
