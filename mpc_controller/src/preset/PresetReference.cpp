// SPDX-License-Identifier: Apache-2.0
#include <mpc_controller/preset/PresetReference.h>
#include "preset_geometry.hpp"
#include "preset_path.hpp"
#include "preset_start.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>
#include <utility>

namespace zephyr::mpc::preset {
namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
const std::vector<std::string> joints{"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};

builtin_interfaces::msg::Time stamp(int64_t ns) {
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<int32_t>(ns / 1000000000);
  t.nanosec = ns % 1000000000;
  return t;
}

PresetStart sample(PresetState& state, const Measurement& m, bool include_observed = false) {
  state.observe(m.hatch, m.picker);
  PresetStart s{m.stamp_ns, m.arm, state.tcp(m.arm)};
  if (include_observed) {
    s.joints.push_back(m.picker);
    s.joints.push_back(m.hatch);
  }
  return s;
}

Measurement settled(PresetState& state, const Read& read, bool hatch, Clock::time_point deadline) {
  PresetStartWindow window;
  while (Clock::now() < deadline) {
    auto m = read();
    if (!state.armInBounds(m.arm, .01)) throw std::runtime_error("Invalid measured arm pose");
    if (window.settled(sample(state, m, hatch))) return m;
    std::this_thread::sleep_for(8ms);
  }
  throw std::runtime_error("Preset start did not settle");
}
}  // namespace

Generate::Response generate(const PresetScenePtr& scene, const Generate::Request& req, const Read& read) {
  if (!scene) throw std::runtime_error("No preset model");
  const double tol = req.joint_limit_tolerance;
  if (!std::isfinite(tol) || tol < 0. || tol > .01)
    throw std::invalid_argument("Invalid preset joint tolerance");
  const PresetLimits limits{req.max_velocity, req.max_acceleration, req.max_jerk};
  PresetState state(scene);
  const auto settle_deadline = Clock::now() + 1s;
  for (;;) {
    auto m = req.require_settled_start ? settled(state, read, false, settle_deadline) : read();
    const auto start = sample(state, m);
    const auto initial_picker = m.picker;
    double max_hatch = m.hatch;
    const auto deadline = Clock::now() + 1500ms;
    auto refresh = [&]() {
      auto next = read();
      if (Clock::now() >= deadline || next.stamp_ns < m.stamp_ns)
        throw std::runtime_error("Preset planning deadline or joint clock regression");
      max_hatch = std::max(max_hatch, next.hatch);
      if (max_hatch - next.hatch > .005 || std::abs(next.picker - initial_picker) > .01)
        throw std::runtime_error("Hatch closing or picker moving during planning");
      m = std::move(next);
      state.observe(m.hatch, m.picker);
    };
    Generate::Response out;
    auto distance = [&](const Arm& q) { return state.clearance(q, tol, req.cargo_clearance); };
    auto path = planPreset(start.joints, req.positions, limits, req.cargo_clearance, [&](const Arm& q) {
      if ((out.probes++ % 8) == 0) refresh();
      return distance(q);
    });
    for (const auto& point : path.points) {
      const auto tf = state.tcp(point.position);
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = "base_footprint";
      pose.pose.position.x = tf.translation().x();
      pose.pose.position.y = tf.translation().y();
      pose.pose.position.z = tf.translation().z();
      const Eigen::Quaterniond q(tf.linear());
      pose.pose.orientation.x = q.x();
      pose.pose.orientation.y = q.y();
      pose.pose.orientation.z = q.z();
      pose.pose.orientation.w = q.w();
      zephyr_msgs::msg::WholeBodyReference body;
      body.posture.name = joints;
      body.posture.position = point.position;
      out.waypoints.push_back(std::move(pose));
      out.whole_body_references.push_back(std::move(body));
      out.time_from_start.push_back(point.time);
    }
    refresh();
    if (distance(m.arm) <= kMonitorDistance || distance(req.positions) < req.cargo_clearance)
      throw std::runtime_error("Preset start or target no longer clear");
    if (req.require_settled_start && !start.near(sample(state, m))) {
      // Discard the whole reference before dispatch. Re-sample within the
      // original settling budget. Never retry a failed clearance check.
      if (Clock::now() >= settle_deadline) throw std::runtime_error("Preset start drifted during planning");
      continue;
    }
    for (size_t i = 0; i < start.joints.size(); ++i)
      if (std::abs(start.joints[i] - m.arm[i]) > .01)
        throw std::runtime_error("Arm moved during path checking: " + joints[i]);
    out.checked_at = stamp(m.stamp_ns);
    out.hatch_position = max_hatch;
    out.picker_position = initial_picker;
    out.minimum_clearance = path.closest;
    out.direct_block = path.via.empty() ? 0. : path.direct_block;
    out.via = std::move(path.via);
    out.success = true;
    return out;
  }
}

// One backwards pass per committed reference. A blocked segment only
// excludes itself and its prefix. It never permits the door to start early.
struct HatchGuard::Approach {
  TimedMotion path;
  Measurement last;
  double picker;
  double from = std::numeric_limits<double>::infinity();

  Approach(PresetState& state, TimedMotion active, const Measurement& m)
      : path(std::move(active)), last(m), picker(m.picker) {
    const auto& g = *path.goal;
    const auto& times = g.time_from_start;
    const auto& samples = g.whole_body_references;
    if (g.mode != TimedMotion::Goal::TIMED_PATH || !std::isfinite(g.posture_weight) ||
        g.posture_weight <= 0. || !std::is_sorted(times.begin(), times.end()) ||
        times.size() < 2 || times.size() != samples.size() || times.front() != 0. ||
        g.base_position_weight != 0. || g.base_yaw_weight != 0.)
      throw std::runtime_error("Expected a timed fixed-arm reference");
    auto point = [&](size_t i) {
      const auto& q = samples[i].posture;
      if (q.name != joints || !state.armInBounds(q.position, .01) ||
          !std::isfinite(times[i]) || times[i] < 0. || times[i] > 3600.)
        throw std::runtime_error("Invalid hatch overlap reference");
      return Measurement{std::llround(times[i] * 1e9), q.position, m.hatch, picker};
    };
    auto end = point(times.size() - 1);
    // Leave at least half the feedback budget for transport and verification.
    const auto deadline = Clock::now() + std::chrono::nanoseconds(kPresetFeedbackNs / 2);
    for (size_t i = times.size() - 1; i > 0 && Clock::now() < deadline; --i) {
      auto start = point(i - 1);
      try {
        state.checkHatchSweep(end, &start, HatchCheck::Reference);
      } catch (const HatchClearanceError&) {
        break;
      }
      from = times[i - 1];
      end = std::move(start);
    }
  }

  bool tracking(const Measurement& m, double elapsed) const {
    if (!(elapsed >= from) || std::abs(m.picker - picker) > .01) return false;
    const auto& times = path.goal->time_from_start;
    const auto& samples = path.goal->whole_body_references;
    // The arm can trail a soft timed target. Match only already-issued
    // samples in the verified suffix, within one fresh feedback window.
    const double oldest = std::max(from, std::min(times.back(), elapsed) - kPresetFeedbackNs * 1e-9);
    auto it = std::upper_bound(times.begin(), times.end(), elapsed);
    while (it != times.begin()) {
      --it;
      if (*it < oldest) break;
      const auto& q = samples[it - times.begin()].posture.position;
      if (std::equal(q.begin(), q.end(), m.arm.begin(),
                     [](double a, double b) { return std::abs(a - b) <= .02; }))
        return true;
    }
    return false;
  }
};

HatchGuard::HatchGuard(PresetScenePtr scene) {
  if (!scene) throw std::runtime_error("No preset model");
  state_ = std::make_unique<PresetState>(std::move(scene));
}
HatchGuard::~HatchGuard() = default;

Overlap::Response HatchGuard::begin(const std::string& id, const Read& read,
                                     const std::function<TimedMotion()>& motion) {
  Overlap::Response out;
  auto m = read();
  state_->observe(m.hatch, m.picker);
  if (m.stamp_ns < 0 || !state_->armInBounds(m.arm, .01))
    throw std::runtime_error("Invalid measured hatch overlap state");
  out.checked_at = stamp(m.stamp_ns);
  out.success = true;  // A successful probe is not permission to move unless ready.
  const auto active = motion();
  if (id.empty() || active.id != id || !active.goal || !std::isfinite(active.elapsed)) {
    approach_.reset();
    return out;
  }
  if (!approach_ || approach_->path.goal != active.goal || approach_->path.id != id) {
    approach_ = std::make_unique<Approach>(*state_, active, m);
    return out;  // Require new measured feedback after computing the suffix.
  }
  auto& plan = *approach_;
  if (m.stamp_ns < plan.last.stamp_ns || active.elapsed < plan.path.elapsed)
    throw std::runtime_error("Hatch overlap clock regression");
  plan.path.elapsed = active.elapsed;
  if (m.stamp_ns == plan.last.stamp_ns) return out;
  auto prior = std::exchange(plan.last, m);
  if (m.stamp_ns - prior.stamp_ns >= kPresetFeedbackNs || !plan.tracking(m, active.elapsed) ||
      std::abs(m.hatch - prior.hatch) > .005)
    return out;
  try {
    state_->checkHatchSweep(m, &prior, HatchCheck::OverlapStart);
  } catch (const HatchClearanceError&) {
    return out;  // Wait with the hatch stopped. A running watch never retries this error.
  }
  const auto verified = motion();
  if (verified.goal != active.goal || verified.id != id || !std::isfinite(verified.elapsed) ||
      verified.elapsed < active.elapsed)
    return out;
  previous_ = m;
  anchor_ = m.arm;
  anchor_.push_back(m.picker);
  out.anchor = anchor_;
  out.ready = true;
  out.message = "clear suffix from " + std::to_string(plan.from) +
                " s, reference at " + std::to_string(active.elapsed) + " s";
  approach_.reset();
  return out;
}

Hatch::Response HatchGuard::check(const Hatch::Request& req, const Read& read) {
  Hatch::Response out;
  // A failed check ends this watch. Only a new preflight may rearm it.
  approach_.reset();
  out.anchor = std::exchange(anchor_, {});
  const bool initial = req.anchor.empty();
  if (initial) {
    previous_ = settled(*state_, read, true, Clock::now() + 4s);
    state_->checkHatchSweep(previous_);
    out.anchor = previous_.arm;
    out.anchor.push_back(previous_.picker);
  } else if (req.anchor != out.anchor) {
    throw std::runtime_error("Hatch anchor does not match an active preflight");
  }

  auto current = read();
  if (initial && std::abs(current.hatch - previous_.hatch) > .005)
    throw std::runtime_error("Hatch moved while checking sweep");
  if (current.stamp_ns == previous_.stamp_ns) {
    // Repeated polls of the same frame do not establish a new zero velocity.
    if (current.arm != previous_.arm || current.picker != previous_.picker || current.hatch != previous_.hatch)
      throw std::runtime_error("Hatch feedback changed without a new timestamp");
  } else {
    state_->checkHatchSweep(current, &previous_);
    previous_ = std::move(current);
  }
  out.checked_at = stamp(previous_.stamp_ns);
  anchor_ = out.anchor;
  out.success = true;
  return out;
}
}  // namespace zephyr::mpc::preset
