// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <memory>
#include <string>
#include <zephyr_msgs/action/execute_cartesian_motion.hpp>

namespace zephyr::mpc {
// A snapshot for non-RT observers. The clock belongs to the committed
// reference, not to the action client's wall timer.
struct TimedMotion {
  using Goal = zephyr_msgs::action::ExecuteCartesianMotion::Goal;
  std::shared_ptr<const Goal> goal;
  std::string id;
  double elapsed = 0.;
};
}  // namespace zephyr::mpc
