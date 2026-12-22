// SPDX-License-Identifier: Apache-2.0
#include <mpc_controller/preset/PresetReference.h>
#include "preset_geometry.hpp"
#include "preset_path.hpp"
#include "preset_start.hpp"
#include <chrono>
#include <thread>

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

Hatch::Response checkHatch(const PresetScenePtr& scene, const Hatch::Request& req, const Read& read) {
  if (!scene) throw std::runtime_error("No preset model");
  PresetState state(scene);
  Hatch::Response out;
  auto& anchor = out.anchor;
  if (req.anchor.empty()) {
    const auto m = settled(state, read, true, Clock::now() + 4s);
    state.checkHatchSweep(m.arm);
    const auto after = read();
    if (after.stamp_ns < m.stamp_ns || std::abs(after.hatch - m.hatch) > .005)
      throw std::runtime_error("Hatch moved while checking sweep");
    anchor = m.arm;
    anchor.push_back(m.picker);
  } else {
    if (req.anchor.size() != 7) throw std::invalid_argument("Invalid hatch anchor");
    anchor = req.anchor;
  }
  const auto current = read();
  Measurement initial{current.stamp_ns, {anchor.begin(), anchor.begin() + 6}, current.hatch, anchor.back()};
  if (!state.armInBounds(current.arm, .01) || !state.armInBounds(initial.arm, .01) ||
      !sample(state, initial).near(sample(state, current)) || std::abs(initial.picker - current.picker) > .01)
    throw std::runtime_error("Arm or picker moved during hatch close");
  out.checked_at = stamp(current.stamp_ns);
  out.success = true;
  return out;
}
}  // namespace zephyr::mpc::preset
