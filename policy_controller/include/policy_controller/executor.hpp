// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>
#include <vector>
#include <joint_reference_limiter/joint_position_limiter.hpp>

namespace policy_controller {
struct Config {
  std::vector<double> lower, upper, max_velocity, max_acceleration;
  double reference_response_time{0.01};
  double max_tracking_error{0.15};
  double max_target_step{0.12};
  double max_update_period{0.05};
  double startup_timeout{2.0};
  double command_timeout{0.15};
  double max_observation_age{0.25};
};

struct Point {
  int64_t offset_ns;
  std::vector<double> positions; // Ordered arm positions, then normalized gripper target.
};

struct Chunk {
  int64_t stamp_ns{0};    // Observation stamp on the ROS timeline.
  int64_t received_ns{0}; // Steady clock at receipt.
  std::vector<Point> points;
};

class Executor {
public:
  static constexpr size_t max_points = 256;
  static constexpr int64_t max_horizon_ns = 5000000000LL;
  void configure(const Config& config);
  bool activate(int64_t ros_ns, int64_t steady_ns, const std::vector<double>& measured, double grip);
  const char* validate(const Chunk& chunk) const;

  // Only a strictly newer observation can replace the verified, preallocated window.
  // Passing nullptr or an old packet continues sampling without renewing the watchdog.
  void update(int64_t ros_ns, int64_t steady_ns, double dt, const std::vector<double>& measured,
              double grip, const Chunk* latest);
  void fault(const char* reason);
  void stop();
  bool faulted() const { return state_ == State::Fault; }
  const char* reason() const { return reason_; }
  const char* state() const;
  int64_t observation_ns() const { return stamp_ns_; }
  const std::vector<double>& position() const { return limiter_.position; }
  const std::vector<double>& velocity() const { return limiter_.speed; }
  const std::vector<double>& target() const { return state_ == State::Running ? target_ : position(); }
  double gripper() const { return gripper_; }

private:
  enum class State { Waiting, Running, Stopped, Fault };
  Config config_;
  zephyr::control::JointPositionLimiter limiter_;
  State state_{State::Stopped};
  const char* reason_{"inactive"};
  double gripper_{0.0};
  std::vector<double> target_;
  int64_t activated_ros_{0}, last_ros_{0}, last_receipt_{0}, stamp_ns_{0};
  std::vector<Point> window_;
  size_t window_size_{0};
  bool valid_feedback(const std::vector<double>& measured, double grip) const;
};
} // namespace policy_controller
