// SPDX-License-Identifier: Apache-2.0
// Adapted from fiveages-sim/arms_ros2_control; see UPSTREAM.md.
/******************************************************************************
 * MPC timing derived from controller rate and ros__parameters (in-process MPC).
 ******************************************************************************/

#pragma once

#include <cmath>

#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>

namespace zephyr::mpc::runtime {

struct MpcExecutionParams {
  double mpc_period_sec{0.05};
};

/** Clamp the requested solve rate to the supported control cadence. */
inline MpcExecutionParams
computeMpcExecutionParams(const double controller_frequency_hz,
                          const int mpc_frequency_param,
                          const rclcpp::Logger &logger) {
  MpcExecutionParams out;
  double mpc_frequency = static_cast<double>(mpc_frequency_param);

  if (mpc_frequency > 0.0) {
    RCLCPP_INFO(logger, "MPC frequency from parameter: %.1f Hz", mpc_frequency);
  }

  if (!(mpc_frequency > 0.0 && mpc_frequency <= controller_frequency_hz)) {
    const double original_frequency = mpc_frequency;
    mpc_frequency = controller_frequency_hz / 4.0;

    if (original_frequency <= 0.0) {
      RCLCPP_WARN(logger,
                  "Invalid MPC frequency (%.1f Hz), using 1/4 of controller "
                  "frequency: %.1f Hz (controller: %.1f Hz)",
                  original_frequency, mpc_frequency, controller_frequency_hz);
    } else if (original_frequency > controller_frequency_hz) {
      RCLCPP_WARN(logger,
                  "MPC frequency (%.1f Hz) exceeds controller frequency (%.1f "
                  "Hz), using 1/4 of controller frequency: %.1f Hz",
                  original_frequency, controller_frequency_hz, mpc_frequency);
    } else {
      RCLCPP_INFO(logger,
                  "MPC frequency not set, using 1/4 of controller frequency: "
                  "%.1f Hz (controller: %.1f Hz)",
                  mpc_frequency, controller_frequency_hz);
    }
  }

  if (mpc_frequency < 10.0) {
    RCLCPP_WARN(logger,
                "MPC frequency (%.1f Hz) is too low, setting minimum frequency "
                "to 10.0 Hz",
                mpc_frequency);
    mpc_frequency = 10.0;
  }

  out.mpc_period_sec = 1.0 / mpc_frequency;
  return out;
}

} // namespace zephyr::mpc::runtime
