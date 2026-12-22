// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ruckig/ruckig.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace zephyr::mpc::preset {
// A scalar progress law keeps every sample on the checked straight joint path.
// Task-owned limits/time stamps are sent to MPC without controller retiming.
inline ruckig::Trajectory<1> presetTiming(const std::vector<double>& start,
    const std::vector<double>& target, const std::vector<double>& velocity,
    const std::vector<double>& acceleration, const std::vector<double>& jerk) {
  if (start.empty() || target.size()!=start.size() || velocity.size()!=start.size() ||
      acceleration.size()!=start.size() || jerk.size()!=start.size())
    throw std::invalid_argument("Preset timing requires one limit per joint");
  ruckig::InputParameter<1> input;
  input.current_position={0.}; input.target_position={1.};
  input.current_velocity=input.target_velocity={0.};
  input.current_acceleration=input.target_acceleration={0.};
  input.max_velocity={1e6};input.max_acceleration={1e6};input.max_jerk={1e6};
  for (size_t j=0;j<start.size();++j) {
    if (!std::isfinite(start[j]) || !std::isfinite(target[j]) ||
        !std::isfinite(velocity[j]) || velocity[j]<=0 ||
        !std::isfinite(acceleration[j]) || acceleration[j]<=0 ||
        !std::isfinite(jerk[j]) || jerk[j]<=0)
      throw std::invalid_argument("Preset timing values must be finite with positive limits");
    const double travel=std::abs(target[j]-start[j]);
    if (travel<1e-12)continue;
    input.max_velocity[0]=std::min(input.max_velocity[0],velocity[j]/travel);
    input.max_acceleration[0]=std::min(input.max_acceleration[0],acceleration[j]/travel);
    input.max_jerk[0]=std::min(input.max_jerk[0],jerk[j]/travel);
  }
  ruckig::Trajectory<1> trajectory;
  ruckig::Ruckig<1> generator;
  if (generator.calculate(input,trajectory)<0 || !std::isfinite(trajectory.get_duration()))
    throw std::runtime_error("Cannot time preset joint path");
  return trajectory;
}
}
