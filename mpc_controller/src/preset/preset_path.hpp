// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "preset_timing.hpp"
#include <array>
#include <limits>
#include <utility>
#include <string>

namespace zephyr::mpc::preset {

using Arm = std::vector<double>;
struct PresetLimits { Arm velocity, acceleration, jerk; };
struct TimedArm { double time; Arm position; };
struct PresetPath {
  std::vector<TimedArm> points;
  double closest = std::numeric_limits<double>::infinity();
  double direct_block = std::numeric_limits<double>::infinity();
  Arm via;
};

// The Z2 ready profile stops at 10 mm. A preset needs another 10 mm
// of nominal clearance for tracking. A start in that buffer may only
// leave it, never approach the obstacle again before reaching clearance.
inline constexpr double kMonitorDistance = .010;
inline constexpr double kPresetClearance = .020;

inline Arm interpolateArm(const Arm& a, const Arm& b, double s) {
  Arm q(a.size());
  for (size_t j = 0; j < q.size(); ++j) q[j] = a[j] + s * (b[j] - a[j]);
  return q;
}

// Probe returns metres, or zero for an inadmissible state (including other
// self collisions and joint limits). Feedback/model errors must throw, not
// trigger a retry against a different scene.
template<class Probe>
PresetPath planPreset(const Arm& start, const Arm& target, const PresetLimits& limits,
                      double clearance, Probe&& probe) {
  if (!std::isfinite(clearance) || clearance < kPresetClearance || start.size() != 6 ||
      target.size() != start.size())
    throw std::runtime_error("Invalid preset clearance or arm dimensions");
  auto distance = [&](const Arm& q) {
    const double d = probe(q);
    if (!std::isfinite(d) || d == std::numeric_limits<double>::max())
      throw std::runtime_error("Invalid preset distance");
    return d;
  };
  const auto finite = [](const Arm& q) {
    return std::all_of(q.begin(), q.end(), [](double v) { return std::isfinite(v); });
  };
  if (!finite(start) || !finite(target)) throw std::runtime_error("Nonfinite preset angles");
  const double initial = distance(start);
  if (initial <= kMonitorDistance)
    throw std::runtime_error("Unsafe preset start, clearance m=" + std::to_string(initial));
  const double final = distance(target);
  if (final < clearance)
    throw std::runtime_error("Unsafe preset goal, clearance m=" + std::to_string(final));

  PresetPath path;
  Arm last_safe = start;
  auto attempt = [&](const Arm& via) {
    path.points.clear();
    path.points.push_back({0., start});
    path.closest = initial;
    double previous = initial;
    auto segment = [&](const Arm& a, const Arm& b) {
      const auto timing = presetTiming(a, b, limits.velocity, limits.acceleration, limits.jerk);
      const double duration = std::max(.02, timing.get_duration());
      const double offset = path.points.back().time;
      if (duration > 200.) throw std::runtime_error("Preset timing exceeds sample budget");
      const int count = static_cast<int>(std::ceil(duration / .02));
      if (path.points.size() + count > 10000)
        throw std::runtime_error("Preset timing exceeds sample budget");
      for (int i = 1; i <= count; ++i) {
        const double t = duration * i / count;
        std::array<double, 1> s, v, acc;
        timing.at_time(t, s, v, acc);
        Arm next = i == count ? b : interpolateArm(a, b, std::clamp(s[0], 0., 1.));
        const auto& prior = path.points.back().position;
        double travel = 0.;
        for (size_t j = 0; j < next.size(); ++j) travel += std::abs(next[j] - prior[j]);
        // Densify near the frame, independently of the action timestamps.
        const int samples = previous < clearance + .030 ?
            std::max(1, static_cast<int>(std::ceil(travel / .005))) : 1;
        for (int k = 1; k <= samples; ++k) {
          const Arm q = k == samples ? next : interpolateArm(prior, next, double(k) / samples);
          const double d = distance(q);
          if (d <= kMonitorDistance || d < std::min(previous, clearance)) {
            if (via.empty()) path.direct_block = d;
            return false;
          }
          path.closest = std::min(path.closest, d);
          previous = d;
          if (via.empty()) last_safe = q;
        }
        path.points.push_back({offset + t, std::move(next)});
      }
      return previous >= clearance;
    };
    // Ruckig reaches zero velocity and acceleration at the common waypoint.
    // Emit it once; the next segment begins at a strictly later time.
    if (via.empty()) return segment(start, target);
    return segment(start, via) && segment(via, target);
  };
  if (attempt({})) return path;

  // Estimate the local direction of increasing geometric clearance just
  // before the obstruction. No joint or direction is privileged. Rank
  // single-axis alternatives too, in case a limit clips the gradient.
  constexpr double delta = .004;
  Arm gradient(start.size());
  std::vector<std::pair<double, Arm>> alternatives;
  const double base = distance(last_safe);
  for (size_t j = 0; j < start.size(); ++j) {
    Arm lo = last_safe, hi = last_safe;
    lo[j] -= delta; hi[j] += delta;
    const double minus = distance(lo), plus = distance(hi);
    gradient[j] = (plus > 0. ? plus : base) - (minus > 0. ? minus : base);
    if (std::max(plus, minus) > base) {
      Arm axis(start.size(), 0.);
      axis[j] = plus > minus ? 1. : -1.;
      alternatives.emplace_back(std::max(plus, minus) - base, std::move(axis));
    }
  }
  std::stable_sort(alternatives.begin(), alternatives.end(),
      [](const auto& a, const auto& b) { return a.first > b.first; });
  double scale = 0.;
  for (double g : gradient) scale = std::max(scale, std::abs(g));
  if (scale > 1e-8) {
    for (double& g : gradient) g /= scale;
    alternatives.insert(alternatives.begin(), {scale, gradient});
  }
  if (alternatives.size() > 4) alternatives.resize(4);
  for (const double step : {.075, .15, .25}) {
    for (const auto& option : alternatives) {
      Arm via = last_safe;
      for (size_t j = 0; j < via.size(); ++j) via[j] += step * option.second[j];
      if (distance(via) < clearance || !attempt(via)) continue;
      path.via = std::move(via);
      return path;
    }
  }
  throw std::runtime_error("No safe preset detour, direct clearance m=" + std::to_string(path.direct_block));
}
}  // namespace zephyr::mpc::preset
