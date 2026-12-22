// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include <zephyr_msgs/srv/generate_preset_reference.hpp>
#include <zephyr_msgs/srv/check_preset_hatch.hpp>

namespace ocs2 { class PinocchioGeometryInterface; }
namespace zephyr::mpc {
class ObservedCollisionModel;
namespace preset {
using Generate = zephyr_msgs::srv::GeneratePresetReference;
using Hatch = zephyr_msgs::srv::CheckPresetHatch;
struct PresetModel;
using PresetScenePtr = std::shared_ptr<const PresetModel>;

// Invoked during configuration. Keep the exact observed MPC model alive and
// share the immutable meshes. The planner owns its pair set and scratch data.
// Unsupported fixed-arm models have no preset service. Invalid supported
// models must fail configuration, never silently skip the geometry checks.
PresetScenePtr makeSceneForModel(std::shared_ptr<const ObservedCollisionModel> observed,
    const ocs2::PinocchioGeometryInterface& geometry, const std::vector<std::string>& joints,
    const std::vector<std::string>& observed_names, const std::string& urdf);
PresetScenePtr makeScene(std::shared_ptr<const ObservedCollisionModel> observed,
    const ocs2::PinocchioGeometryInterface& geometry, const std::vector<std::string>& joints,
    const std::vector<std::string>& observed_names, const std::string& urdf, const std::string& srdf);
std::string presetSemantics(const std::string& package);
bool matchesDescription(const PresetScenePtr& scene, const std::string& description);

struct Measurement {
  int64_t stamp_ns;
  std::vector<double> arm;
  double hatch, picker;
};
// Throw on expired/invalid feedback or a changed model. No hardware interface,
// ROS executor, action client or mutable solver state enters the generator.
using Read = std::function<Measurement()>;
Generate::Response generate(const PresetScenePtr& scene, const Generate::Request& request, const Read& read);
Hatch::Response checkHatch(const PresetScenePtr& scene, const Hatch::Request& request, const Read& read);
}  // namespace preset
}  // namespace zephyr::mpc
