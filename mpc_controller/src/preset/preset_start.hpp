// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

namespace zephyr::mpc::preset {

struct PresetStart {
  std::int64_t stamp_ns;
  std::vector<double> joints;
  Eigen::Isometry3d tcp;

  // Leave margin for dispatch. MPC independently enforces 5 mm, 0.03 rad
  // and 0.01 rad per weighted joint against its own latest measurement.
  bool near(const PresetStart& other) const {
    if (joints.size() != other.joints.size()) return false;
    for (size_t i = 0; i < joints.size(); ++i)
      if (!(std::abs(joints[i] - other.joints[i]) <= .005)) return false;
    return (tcp.translation() - other.tcp.translation()).norm() <= .002 &&
        Eigen::Quaterniond(tcp.linear()).angularDistance(Eigen::Quaterniond(other.tcp.linear())) <= .012;
  }
};

// Compare against the first sample in the window to detect cumulative drift
// even when each individual update is small. Repeated stamps never count.
class PresetStartWindow {
public:
  bool settled(const PresetStart& current) {
    if (!anchor_ || current.stamp_ns < last_ns_ || current.stamp_ns - last_ns_ > 60000000 ||
        !anchor_->near(current)) {
      anchor_ = current;
      last_ns_ = current.stamp_ns;
      samples_ = 1;
      return false;
    }
    if (current.stamp_ns == last_ns_) return false;
    last_ns_ = current.stamp_ns;
    return ++samples_ >= 4 && current.stamp_ns - anchor_->stamp_ns >= 120000000;
  }

private:
  std::optional<PresetStart> anchor_;
  std::int64_t last_ns_{0};
  unsigned samples_{0};
};
}  // namespace zephyr::mpc::preset
