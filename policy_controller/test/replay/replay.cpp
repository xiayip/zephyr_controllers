// Offline reference replay only. Recorded feedback is independent of replay outputs.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <vector>

#include "policy_controller/executor.hpp"

namespace {
constexpr int64_t second = 1000000000;
constexpr int64_t tick = second / 200;
constexpr int64_t age = 80000000;
constexpr int64_t origin = second + second / 10;
constexpr int fps = 30;

struct Frame {
  std::array<double, 7> state, action;
  std::array<double, 6> velocity;
};

struct Error {
  double sum_sq = 0, peak = 0;

  void add(double value) {
    sum_sq += value * value;
    peak = std::max(peak, std::abs(value));
  }
};

int64_t frame_ns(int index) { return std::llround(index * static_cast<double>(second) / fps); }

bool replay(int episode, const std::vector<Frame>& frames) {
  policy_controller::Config config;
  config.lower = {-2.8, 0, 0, -1.88, -1.57, -3.14};
  config.upper = {2.8, 3.63, 4.23, 1.60, 1.57, 3.14};
  config.max_velocity = {4, 3, 3, 5, 5, 5};
  config.max_acceleration = {24, 20, 20, 40, 40, 40};
  policy_controller::Executor runner;
  runner.configure(config);
  const auto& initial = frames.front().state;
  std::vector<double> q(initial.begin(), initial.begin() + 6);
  const auto fail = [episode](int64_t t, const char* reason) {
    std::cerr << "episode=" << episode << " t_ns=" << t << " fault=" << reason << '\n';
    return false;
  };
  if (!runner.activate(second - 1, second - 1, q, initial.back())) {
    return fail(-second / 10, "activation failed");
  }

  // Pad both ends with edge values. The first observation is at recording time
  // -100 ms, so its 80 ms delivery delay does not skip the first real actions.
  const int last = static_cast<int>(frames.size()) - 1;
  const int64_t end = ((frame_ns(last) + tick - 1) / tick) * tick;
  policy_controller::Chunk chunk;
  int source = -3, index = 0, samples = 0, edges = 0;
  int64_t max_delay = 0;
  Error pos, vel;
  for (int64_t t = age - second / 10; t <= end; t += tick) {
    const auto now = origin + t;
    if (t == frame_ns(source) + age) {
      chunk.stamp_ns = origin + frame_ns(source);
      chunk.received_ns = now;
      chunk.points.clear();
      for (int k = 0; k <= fps / 2; ++k) {
        const auto& a = frames[std::clamp(source + k, 0, last)].action;
        chunk.points.push_back({frame_ns(source + k) - frame_ns(source), {a.begin(), a.end()}});
      }
      if (const char* error = runner.validate(chunk)) return fail(t, error);
      source += 3; // Query at 10 Hz on the original 30 Hz sample grid.
    }

    if (index < last && t >= frame_ns(index + 1)) {
      ++index;
      if (frames[index].action.back() != frames[index - 1].action.back()) {
        ++edges;
        max_delay = std::max(max_delay, t - frame_ns(index));
      }
    }
    const Frame& a = frames[index];
    const Frame& b = frames[std::min(index + 1, last)];
    const double weight = std::max<int64_t>(0, t - frame_ns(index)) /
                          static_cast<double>(frame_ns(index + 1) - frame_ns(index));
    const auto lerp = [weight](double x, double y) { return x + weight * (y - x); };
    for (size_t j = 0; j < q.size(); ++j) q[j] = lerp(a.state[j], b.state[j]);
    runner.update(now, now, 0.005, q, lerp(a.state.back(), b.state.back()), &chunk);
    if (runner.faulted()) return fail(t, runner.reason());
    if (t < 0) continue;
    // Match every zero-order-held gripper target on its first eligible tick.
    if (runner.gripper() != a.action.back()) return fail(t, "gripper event mismatch");
    for (size_t j = 0; j < q.size(); ++j) {
      if (!std::isfinite(runner.position()[j]) || !std::isfinite(runner.velocity()[j])) {
        return fail(t, "non-finite arm output");
      }
      pos.add(runner.position()[j] - lerp(a.action[j], b.action[j]));
      vel.add(runner.velocity()[j] - lerp(a.velocity[j], b.velocity[j]));
      ++samples;
    }
  }
  std::cout << std::fixed << std::setprecision(6) << "episode=" << episode << " frames=" << frames.size()
            << " ticks=" << samples / 6 << " position_rmse_rad=" << std::sqrt(pos.sum_sq / samples)
            << " position_max_rad=" << pos.peak
            << " velocity_rmse_rad_s=" << std::sqrt(vel.sum_sq / samples)
            << " velocity_max_rad_s=" << vel.peak << " gripper_events=" << edges
            << " max_event_delay_ms=" << max_delay / 1e6 << '\n';
  return true;
}
} // namespace

int main() {
  int count;
  if (!(std::cin >> count) || count <= 0) return 2;
  for (int i = 0; i < count; ++i) {
    int episode, size;
    if (!(std::cin >> episode >> size) || size < 2) return 2;
    std::vector<Frame> frames(size);
    for (auto& row : frames) {
      for (auto& value : row.state) std::cin >> value;
      for (auto& value : row.action) std::cin >> value;
      for (auto& value : row.velocity) std::cin >> value;
      if (!std::cin) return 2;
    }
    if (!replay(episode, frames)) return 1;
  }
  std::cin >> std::ws;
  return std::cin.eof() ? 0 : 2;
}
