// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <mpc_controller/preset/PresetReference.h>
#include <Eigen/Geometry>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace zephyr::mpc::preset {
inline bool presetInBounds(double value, double lower, double upper, double tolerance) {
  return std::isfinite(value) && std::isfinite(tolerance) && tolerance >= 0. && value >= lower - tolerance &&
         value <= upper + tolerance;
}

// Only a geometric rejection may defer overlap. Invalid feedback/model errors
// must propagate to the caller.
struct HatchClearanceError : std::runtime_error { using std::runtime_error::runtime_error; };
enum class HatchCheck { Feedback, OverlapStart, Reference };

// Share only the model. A BT tick never writes the MPC worker's FK or collision data.
class PresetState {
 public:
  explicit PresetState(PresetScenePtr scene);
  ~PresetState();
  void observe(double hatch, double finger);
  bool armInBounds(const std::vector<double>& arm, double tolerance) const;
  Eigen::Isometry3d tcp(const std::vector<double>& arm);
  double clearance(const std::vector<double>& arm, double tolerance, double margin);
  void checkHatchSweep(const Measurement& current, const Measurement* previous = nullptr,
                       HatchCheck mode = HatchCheck::Feedback);

 private:
  struct Data;
  std::unique_ptr<Data> d_;
};
}  // namespace zephyr::mpc::preset
