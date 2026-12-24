// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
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
  using SpeedLimits = std::array<double, MotionSpeeds::Count>;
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
  bool collision_feedback_unavailable{false};
  bool belowSettleLimits(const SpeedLimits& limits) const {
    if (!speeds.valid || !std::isfinite(gripper_speed) || gripper_speed < 0 || gripper_speed > 0.02)
      return false;
    for (size_t i = 0; i < limits.size(); ++i)
      if (!std::isfinite(speeds.values[i]) || speeds.values[i] < 0 || speeds.values[i] > limits[i])
        return false;
    return true;
  }
};

// The sole RT writer sees every cycle, including short interruptions between
// status polls and samples dropped when the nonblocking mailbox is busy.
class MotionSamples {
public:
  static constexpr int64_t max_gap_ns = 100000000;
  MotionSample::SpeedLimits settle_limits{0.005, 0.03, 0.03, 0.01, 0.03}; // configuration only

  bool tryWrite(const MotionSample& sample) {
    if (!sample.stop_ack || !sample.valid || sample.received_ns <= 0 ||
        !sample.belowSettleLimits(settle_limits)) {
      if (last_ack_) quiet_since_.store(0);
      last_ack_ = 0;
    } else {
      if (sample.stop_ack != last_ack_ || sample.activation_epoch != last_epoch_ ||
          sample.reason != last_reason_ || sample.received_ns < last_ns_ ||
          sample.received_ns - last_ns_ > max_gap_ns)
        quiet_since_.store(sample.received_ns);
      last_ack_ = sample.stop_ack;
      last_epoch_ = sample.activation_epoch;
      last_reason_ = sample.reason;
      last_ns_ = sample.received_ns;
    }
    // A busy status mailbox must not hide the last RT fault at deactivation.
    const bool reconnect = sample.reason == MotionStatus::COLLISION_BLOCKED &&
                           sample.collision_feedback_unavailable;
    const bool allowed = sample.valid && (sample.reason == MotionStatus::NONE ||
                                         sample.reason == MotionStatus::TIMED_OUT || reconnect);
    needs_reconnect_.store(reconnect, std::memory_order_relaxed);
    allowed_epoch_.store(allowed ? sample.activation_epoch : 0, std::memory_order_release);
    return mailbox_.tryWrite(sample);
  }
  MotionSample read() const { return mailbox_.read(); }
  int64_t quietSince() const { return quiet_since_.load(); }
  bool canReconfigure(uint64_t epoch, const std::function<bool()>& feedback_ready) const {
    if (allowed_epoch_.load(std::memory_order_acquire) != epoch) return false;
    return !needs_reconnect_.load(std::memory_order_relaxed) || (feedback_ready && feedback_ready());
  }
private:
  std::atomic<uint64_t> allowed_epoch_{0};
  std::atomic_bool needs_reconnect_{false};
  TryWriteMailbox<MotionSample> mailbox_;
  std::atomic<int64_t> quiet_since_{0};
  uint64_t last_ack_{0}, last_epoch_{0};
  uint16_t last_reason_{MotionStatus::NONE};
  int64_t last_ns_{0};
};
struct MotionRuntime {
  MotionSamples samples;
  std::atomic<uint64_t> stop_request{0}, stop_release{0};
  // Inactivity alone is not evidence that the final hold command was delivered.
  std::atomic_bool active{false};
  // The non-RT profile coordinator gates output during reference/profile handoff.
  std::atomic_bool profile_output_allowed{false};
  std::atomic<uint64_t> activation_epoch{0}, stopped_epoch{0};
  std::atomic<int64_t> activated_ns{0};
  // Updated only after a valid stream reference commit; checked on the control clock.
  std::atomic_bool stream_enabled{false};
  std::atomic<int64_t> stream_received_ns{0};
  std::atomic<int64_t> stream_expired_age_ns{0};
  int64_t stream_timeout_ns{100000000}; // initialization-only
  std::atomic_bool stream_mode{false}; // changed only at activation
  // Configuration-time callback, used only by non-RT admission. Observed joints
  // continue receiving feedback while this controller owns no interfaces.
  std::function<bool()> collision_feedback_ready;
  bool streamExpired(int64_t now) {
    if (!stream_enabled.load()) return false;
    const auto received = stream_received_ns.load();
    // update() samples its clock before this atomic load. A callback can
    // publish a newer receipt in between; that message is fresh, not expired.
    // Both timestamps are internal steady-clock values, not remote stamps.
    const bool expired = received <= 0 || (now > received && now-received > stream_timeout_ns);
    if (expired) stream_expired_age_ns.store(received > 0 ? now-received : -1);
    return expired;
  }
  void activate() {
    stream_enabled.store(false);
    stream_received_ns.store(0);
    stream_expired_age_ns.store(0);
    activated_ns.store(motionSteadyNs());
    activation_epoch.fetch_add(1);
    active.store(true);
  }
  bool stopRequested() const { return stop_request.load() != stop_release.load(); }
  bool canReconfigure() const {
    const auto epoch = activation_epoch.load();
    if (active.load() || stream_enabled.load() || stopRequested() || stopped_epoch.load() != epoch)
      return false;
    if (epoch == 0) return true; // Configured but never owned any command interfaces.
    return samples.canReconfigure(epoch, collision_feedback_ready);
  }
  // Input ownership is independent of the selected joint output algorithm.
  bool streamOutputAllowed() const {
    return !stream_mode || (stream_enabled.load() && !stopRequested());
  }
};
}  // namespace zephyr::mpc
