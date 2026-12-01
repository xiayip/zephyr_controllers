// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <mpc_controller/control/ControlSafety.h>
#include <mpc_controller/control/MeasuredMotion.h>
#include <zephyr_msgs/msg/controller_motion_status.hpp>

namespace zephyr::mpc {
using MotionStatus = zephyr_msgs::msg::ControllerMotionStatus;
inline int64_t motionSteadyNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}
// Inputs are validated at Action admission/reference generation. Zero means
// automatic but finite; explicit positive deadlines retain their original meaning.
inline double motionTimeoutSeconds(double requested, double reference_duration, double settle_time) {
  return requested > 0 ? requested :
      reference_duration + settle_time + std::max(5.0, 0.25 * reference_duration);
}
// One bounded snapshot from the control loop. No ROS publishing or Action work in RT.
struct MotionSample {
  std::array<double, 7> pose{0, 0, 0, 0, 0, 0, 1};
  std::array<double, 32> whole_body_state{}; // Bounded RT snapshot; model order.
  size_t whole_body_size{0};
  MotionSpeeds speeds;
  double gripper_speed{0}; // normalized closure/s, separate from arm rad/s
  int64_t stamp_ns{0}, received_ns{0};
  double reference_time{0};
  uint64_t stop_ack{0};
  uint64_t activation_epoch{0};
  uint64_t profile_revision{0};
  uint8_t profile_base_mode{0};
  double profile_tcp_cost_scale{1.0}, profile_input_cost_scale{1.0};
  uint8_t state{MotionStatus::INACTIVE};
  uint16_t reason{MotionStatus::NONE};
  bool valid{false};
};
struct MotionRuntime {
  TryWriteMailbox<MotionSample> samples;
  std::atomic<uint64_t> stop_request{0}, stop_release{0};
  // Inactivity alone is not evidence that the final hold command was delivered.
  std::atomic_bool active{false};
  // The non-RT profile coordinator gates output during reference/profile handoff.
  std::atomic_bool profile_output_allowed{false};
  std::atomic<uint64_t> activation_epoch{0}, stopped_epoch{0};
  // Updated only after a valid stream reference commit; checked on the control clock.
  std::atomic_bool stream_enabled{false};
  std::atomic<int64_t> stream_received_ns{0};
  int64_t stream_timeout_ns{100000000}; // initialization-only
  bool stream_mode{false}; // initialization-only
  bool streamExpired(int64_t now) const {
    if (!stream_enabled.load()) return false;
    const auto received = stream_received_ns.load();
    // update() samples its clock before this atomic load. A callback can
    // publish a newer receipt in between; that message is fresh, not expired.
    // Both timestamps are internal steady-clock values, not remote stamps.
    return received <= 0 || (now > received && now-received > stream_timeout_ns);
  }
  void activate() {
    stream_enabled.store(false);
    stream_received_ns.store(0);
    activation_epoch.fetch_add(1);
    active.store(true);
  }
  bool stopRequested() const { return stop_request.load() != stop_release.load(); }
  // Input ownership is independent of the selected joint output algorithm.
  bool streamOutputAllowed() const {
    return !stream_mode || (stream_enabled.load() && !stopRequested());
  }
};
}  // namespace zephyr::mpc
