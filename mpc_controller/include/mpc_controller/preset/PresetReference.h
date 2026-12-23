// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include <zephyr_msgs/srv/generate_preset_reference.hpp>
#include <zephyr_msgs/srv/check_preset_hatch.hpp>
#include <zephyr_msgs/srv/begin_hatch_overlap.hpp>
#include <mpc_controller/control/TimedMotion.h>

namespace ocs2 { class PinocchioGeometryInterface; }
namespace zephyr::mpc {
class ObservedCollisionModel;
namespace preset {
using Generate = zephyr_msgs::srv::GeneratePresetReference;
using Hatch = zephyr_msgs::srv::CheckPresetHatch;
using Overlap = zephyr_msgs::srv::BeginHatchOverlap;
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

// Keep in sync with the BT hatch watchdog.
inline constexpr int64_t kPresetFeedbackNs = 250000000;

struct Measurement {
  int64_t stamp_ns;
  std::vector<double> arm;
  double hatch, picker;
};
// Throw on expired/invalid feedback or a changed model. No hardware interface,
// ROS executor, action client or mutable solver state enters the generator.
using Read = std::function<Measurement()>;
Generate::Response generate(const PresetScenePtr& scene, const Generate::Request& request, const Read& read);

// One guard per non-RT worker. The BT echoes the initial anchor unchanged;
// successive measurements determine the per-body motion allowance.
class PresetState;
class HatchGuard {
 public:
  explicit HatchGuard(PresetScenePtr scene);
  ~HatchGuard();
  Hatch::Response check(const Hatch::Request& request, const Read& read);
  Overlap::Response begin(const std::string& id, const Read& read,
                          const std::function<TimedMotion()>& motion);

 private:
  std::unique_ptr<PresetState> state_;
  std::vector<double> anchor_;
  Measurement previous_{};
  struct Approach;
  std::unique_ptr<Approach> approach_;
};
}  // namespace preset
}  // namespace zephyr::mpc
