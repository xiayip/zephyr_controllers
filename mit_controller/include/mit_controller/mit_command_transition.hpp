#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace mit_controller {

struct MitCommand {
  double position, velocity, kp, kd, t_ff;

  bool pure_torque() const noexcept {
    return kp == 0.0 && kd == 0.0 && velocity == 0.0;
  }

  double torque(double q, double dq) const noexcept {
    return t_ff + kp * (position - q) + kd * (velocity - dq);
  }
};

// One clock for the whole chain. A tick can advance the gains only after
// the previous complete tuple has passed through the MIT output stage.
class MitCommandTransition {
public:
  enum class State { Ready, Ramping, Confirming, Fault };

  void start(double duration, std::size_t cycles, double sequence) noexcept {
    duration_ = duration;
    step_ = 1.0 / static_cast<double>(cycles);
    sequence_ = sequence;
    progress_ = 0.0;
    elapsed_ = 0.0;
    state_ = State::Ramping;
  }

  bool advance(double dt, double sequence, bool quiet = true) noexcept {
    if (ready())
      return true;
    elapsed_ += dt;
    if (state_ == State::Fault || !std::isfinite(dt) || dt <= 0.0 ||
        !std::isfinite(sequence) || sequence <= 0.0 || sequence < sequence_ ||
        elapsed_ > duration_ + 0.1) {
      state_ = State::Fault;
      return false;
    }
    if (sequence == sequence_)
      return true;
    sequence_ = sequence;
    if (!quiet)
      return true;
    if (state_ == State::Confirming) {
      state_ = State::Ready;
      return true;
    }
    progress_ = std::min(1.0, progress_ + std::min(step_, dt / duration_));
    if (progress_ >= 1.0)
      state_ = State::Confirming;
    return true;
  }

  MitCommand apply(MitCommand target) const noexcept {
    target.kp *= progress_ * progress_;
    target.kd *= progress_;
    return target;
  }

  bool fresh(double seq) const noexcept {
    return std::isfinite(seq) && seq > sequence_;
  }
  bool ready() const noexcept { return state_ == State::Ready; }
  void fault() noexcept { state_ = State::Fault; }

private:
  State state_{State::Ready};
  double duration_{}, step_{}, sequence_{}, elapsed_{}, progress_{1.0};
};

} // namespace mit_controller
