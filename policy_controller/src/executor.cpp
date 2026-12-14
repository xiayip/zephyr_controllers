// SPDX-License-Identifier: Apache-2.0
#include "policy_controller/executor.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <stdexcept>

namespace policy_controller {
namespace {
bool normalized(double value) { return std::isfinite(value) && value >= 0. && value <= 1.; }
bool expired(int64_t delta_ns, double seconds) { return delta_ns > seconds * 1e9; }
} // namespace

void Executor::configure(const Config& config) {
  for (const double v : {config.max_target_step, config.max_update_period, config.startup_timeout,
                         config.command_timeout, config.max_observation_age}) {
    if (!std::isfinite(v) || v <= 0.)
      throw std::invalid_argument("guard thresholds must be finite and positive");
  }
  if (config.max_update_period > 0.05)
    throw std::invalid_argument("max_update_period exceeds the limiter's 50 ms bound");
  limiter_.configure(config.max_velocity, config.max_acceleration, config.lower, config.upper,
                     config.max_tracking_error, config.reference_response_time);
  config_ = config;
  target_.resize(config.lower.size());
  window_.resize(max_points);
  for (auto& p : window_) p.positions.resize(target_.size() + 1);
  state_ = State::Stopped;
}

bool Executor::valid_feedback(const std::vector<double>& q, double grip) const {
  if (q.empty() || q.size() != target_.size() || !normalized(grip)) return false;
  for (size_t i = 0; i < q.size(); ++i)
    if (!std::isfinite(q[i]) || q[i] < config_.lower[i] || q[i] > config_.upper[i]) return false;
  return true;
}

bool Executor::activate(int64_t ros_ns, int64_t steady_ns, const std::vector<double>& q, double grip) {
  if (ros_ns < 0 || steady_ns < 0 || !valid_feedback(q, grip)) return false;
  limiter_.reset(q);
  target_ = q;
  gripper_ = grip;
  last_receipt_ = steady_ns;
  activated_ros_ = last_ros_ = ros_ns;
  stamp_ns_ = 0;
  window_size_ = 0;
  state_ = State::Waiting;
  reason_ = "waiting for a new observation";
  return true;
}

const char* Executor::validate(const Chunk& c) const {
  if (c.stamp_ns <= 0) return "invalid observation timestamp";
  if (c.points.size() < 2 || c.points.size() > max_points) return "invalid point count";
  if (c.points.front().offset_ns != 0) return "first point must be at observation time";
  const Point* prev = nullptr;
  for (const auto& p : c.points) {
    if (p.offset_ns > max_horizon_ns || (prev && p.offset_ns <= prev->offset_ns))
      return "invalid sample times";
    if (p.positions.size() != config_.lower.size() + 1) return "wrong position count";
    if (!normalized(p.positions.back())) return "invalid gripper target";
    for (size_t i = 0; i < config_.lower.size(); ++i) {
      double value = p.positions[i];
      if (!std::isfinite(value) || value < config_.lower[i] || value > config_.upper[i])
        return "invalid joint target or position limit";
      if (prev && std::abs(value - prev->positions[i]) > config_.max_target_step)
        return "discontinuous waypoints";
    }
    prev = &p;
  }
  return nullptr;
}

const char* Executor::state() const {
  switch (state_) {
  case State::Waiting:
    return "WAITING";
  case State::Running:
    return "RUNNING";
  case State::Stopped:
    return "STOPPED";
  case State::Fault:
    return "FAULT";
  }
  return "UNKNOWN";
}

void Executor::fault(const char* reason) {
  if (faulted()) return;
  limiter_.stop();
  state_ = State::Fault;
  reason_ = reason;
}

void Executor::stop() {
  if (faulted()) return;
  limiter_.stop();
  state_ = State::Stopped;
  reason_ = "stop requested";
}

void Executor::update(int64_t now, int64_t steady, double dt, const std::vector<double>& q, double grip,
                      const Chunk* c) {
  if (faulted()) return;
  if (!valid_feedback(q, grip)) return fault("invalid hardware feedback");
  if (!std::isfinite(dt) || dt <= 0. || dt > config_.max_update_period)
    return fault("invalid update period");
  if (now < last_ros_ || steady < last_receipt_) return fault("clock moved backwards");
  last_ros_ = now;
  for (size_t i = 0; i < q.size(); ++i)
    if (std::abs(position()[i] - q[i]) > config_.max_tracking_error)
      return fault("joint tracking error");
  if (state_ == State::Stopped) return;

  // Check the preceding deadline before accepting a replacement. A late packet
  // must never mask a missed watchdog, even on the very first update after a gap.
  if (state_ == State::Waiting) {
    if (expired(steady - last_receipt_, config_.startup_timeout)) return fault("startup timeout");
  } else {
    if (expired(steady - last_receipt_, config_.command_timeout)) return fault("command timeout");
    if (expired(now - stamp_ns_, config_.max_observation_age)) return fault("observation expired");
    if (now - stamp_ns_ > window_[window_size_ - 1].offset_ns) return fault("action window exhausted");
  }
  if (c && c->stamp_ns > activated_ros_ && c->stamp_ns > stamp_ns_) {
    if (c->received_ns < last_receipt_) return fault("reordered receipt");
    if (c->stamp_ns > now || c->received_ns > steady) return fault("future observation or receipt");
    if (expired(now - c->stamp_ns, config_.max_observation_age)) return fault("observation expired");
    if (expired(steady - c->received_ns, config_.command_timeout)) return fault("command expired");
    if (const auto* error = validate(*c)) return fault(error);
    if (now - c->stamp_ns > c->points.back().offset_ns) return fault("action window exhausted");
    stamp_ns_ = c->stamp_ns;
    last_receipt_ = c->received_ns;
    window_size_ = c->points.size();
    for (size_t i = 0; i < window_size_; ++i) {
      const auto& src = c->points[i];
      window_[i].offset_ns = src.offset_ns;
      std::copy(src.positions.begin(), src.positions.end(), window_[i].positions.begin());
    }
  }
  if (!window_size_) return;
  const auto age = now - stamp_ns_;
  const auto end = window_.begin() + window_size_;
  const auto next = std::upper_bound(window_.begin(), end, age,
                                     [](int64_t time, const Point& p) { return time < p.offset_ns; });
  const auto& before = *std::prev(next);
  const auto& after = next == end ? before : *next;
  const double u =
      next == end ? 0. : double(age - before.offset_ns) / double(after.offset_ns - before.offset_ns);
  for (size_t i = 0; i < q.size(); ++i) {
    const double value = before.positions[i] + u * (after.positions[i] - before.positions[i]);
    if (std::abs(value - target_[i]) > config_.max_target_step ||
        std::abs(value - position()[i]) > config_.max_target_step)
      return fault("discontinuous or unreachable sampled target");
    target_[i] = value;
  }
  if (!limiter_.stepPosition(q, target_, dt)) return fault("joint output limit");
  // Gripper labels are held commands. Do not begin closing before an event.
  gripper_ = before.positions.back();
  state_ = State::Running;
  reason_ = "tracking";
}
} // namespace policy_controller
