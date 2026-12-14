// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

namespace zephyr::control {
// Final command limits, independent of OCS2's soft penalties. Emergency hold
// overrides acceleration limits. No jerk guarantee is made.
class JointPositionLimiter {
public:
  void configure(std::vector<double> velocity, std::vector<double> acceleration,
                 std::vector<double> lower, std::vector<double> upper, double tracking,
                 double response_time = 0.01, double position_tolerance = 0.0) {
    const auto n = velocity.size();
    if (!n || acceleration.size() != n || lower.size() != n || upper.size() != n ||
        !std::isfinite(tracking) || tracking <= 0 ||
        !std::isfinite(response_time) || response_time < 0 ||
        !std::isfinite(position_tolerance) || position_tolerance < 0)
      throw std::invalid_argument("joint position output limits");
    for (size_t i=0; i<n; ++i)
      if (!std::isfinite(velocity[i]) || velocity[i]<=0 || !std::isfinite(acceleration[i]) ||
          acceleration[i]<=0 || !std::isfinite(lower[i]) || !std::isfinite(upper[i]) || lower[i]>=upper[i])
        throw std::invalid_argument("joint position limit");
    vmax_=std::move(velocity); amax_=std::move(acceleration);
    lower_=std::move(lower); upper_=std::move(upper); tracking_=tracking;
    response_time_=response_time;
    position_tolerance_=position_tolerance;
    speed.assign(n,0); position.assign(n,0);
    next_speed_.resize(n); next_position_.resize(n);
  }
  void reset(const std::vector<double>& measured) {
    if (measured.size()!=position.size()) throw std::invalid_argument("joint position reset dimensions");
    position=measured; stop();
  }
  void stop() { std::fill(speed.begin(),speed.end(),0.0); }
  // Cleanup/shutdown can run after deactivate released all interfaces. Stop
  // the internal velocity even then; absence of a held command is not a valid
  // activation/reset and must not throw from the lifecycle cleanup callback.
  bool hold(const std::vector<double>& last_sent) {
    stop();
    if (position.empty() || last_sent.size()!=position.size()) return false;
    position=last_sent;
    return true;
  }
  // Track the sampled nominal POSITION trajectory, never accumulate the
  // optimized velocity on an independent reference. The latter adds an outer
  // integrator around the real position servo and can oscillate with actuator
  // lag, even though an instantaneous GenericSystem mock tracks it well.
  // Derive velocity from the position actually sent, including during replans
  // and acceleration limiting; forwarding nominal qdot would be inconsistent.
  bool stepPosition(const std::vector<double>& measured, const std::vector<double>& target, double dt) {
    if (measured.size()!=position.size() || target.size()!=position.size() ||
        !std::isfinite(dt) || dt<=0 || dt>0.05) return false;
    for (size_t i=0;i<position.size();++i) {
      if (!std::isfinite(measured[i]) || !std::isfinite(target[i]) ||
          !std::isfinite(position[i]) || !std::isfinite(speed[i]) ||
          measured[i]<lower_[i]-position_tolerance_ || measured[i]>upper_[i]+position_tolerance_ ||
          target[i]<lower_[i]-position_tolerance_ || target[i]>upper_[i]+position_tolerance_ ||
          position[i]<lower_[i]-position_tolerance_ || position[i]>upper_[i]+position_tolerance_ ||
          std::abs(position[i]-measured[i])>tracking_) return false;
      // Feedback and a rollout initialized from it can straddle a model bound.
      // Keep the observation unchanged and project only the requested output.
      // Starting outside the bound may hold or move inward, never farther out;
      // the same velocity/acceleration and tracking checks still apply.
      const double error=std::clamp(target[i],lower_[i],upper_[i])-position[i];
      const double dv=amax_[i]*dt;
      const double braking=std::sqrt(dv*dv+2*amax_[i]*std::abs(error))-dv;
      const double desired=std::copysign(
          std::min({vmax_[i],std::abs(error)/(dt+response_time_),braking}),error);
      next_speed_[i]=std::clamp(desired,speed[i]-dv,speed[i]+dv);
      next_position_[i]=position[i]+next_speed_[i]*dt;
      if (next_position_[i]<std::min(lower_[i],position[i]) ||
          next_position_[i]>std::max(upper_[i],position[i]) ||
          std::abs(next_position_[i]-measured[i])>tracking_) return false;
    }
    // A rejected later joint must not partially advance the reference state.
    std::copy(next_position_.begin(),next_position_.end(),position.begin());
    std::copy(next_speed_.begin(),next_speed_.end(),speed.begin());
    return true;
  }
  std::vector<double> position, speed;
private:
  std::vector<double> vmax_,amax_,lower_,upper_;
  std::vector<double> next_position_,next_speed_;
  double tracking_{0.15};
  double response_time_{0.01};
  double position_tolerance_{0.0};
};
} // namespace zephyr::control
