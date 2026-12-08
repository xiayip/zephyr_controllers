// SPDX-License-Identifier: Apache-2.0
#include <mpc_controller/control/MotionProfileServer.h>
#include <cmath>

namespace zephyr::mpc {
namespace {
constexpr int64_t kFeedbackAgeNs = 200000000;
zephyr_msgs::msg::MotionProfile message(const RuntimeProfileConfig& config) {
  zephyr_msgs::msg::MotionProfile result;
  result.base_mode = config.base_mode;
  result.tcp_cost_scale = config.tcp_cost_scale;
  result.input_cost_scale = config.input_cost_scale;
  return result;
}
bool fresh(const MotionSample& sample, int64_t now) {
  return sample.valid && sample.received_ns > 0 && now >= sample.received_ns &&
         now - sample.received_ns <= kFeedbackAgeNs;
}
bool baseStopped(const MotionSample& sample) {
  const auto& speed = sample.speeds;
  const auto linear = speed.values[MotionSpeeds::BaseLinear];
  const auto angular = speed.values[MotionSpeeds::BaseAngular];
  return speed.valid && std::isfinite(linear) && std::isfinite(angular) &&
      linear >= 0 && linear < 0.01 && angular >= 0 && angular < 0.02;
}
}  // namespace

MotionProfileServer::MotionProfileServer(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
    std::shared_ptr<TcpReferenceManager> reference,
    std::shared_ptr<RuntimeMotionProfile> profile,
    std::shared_ptr<MotionRuntime> runtime,
    rclcpp::CallbackGroup::SharedPtr callback_group)
    : node_(node), reference_(std::move(reference)), profile_(std::move(profile)),
      runtime_(std::move(runtime)) {
  runtime_->profile_output_allowed = false;
  requested_config_ = profile_->requestedConfig();
  detail_ = "waiting for initial MPC policy";
  publisher_ = rclcpp::create_publisher<ProfileStatus>(node_, "~/motion_profile_status", 1);
  service_ = node_->create_service<SetProfile>("~/set_motion_profile",
      [this](SetProfile::Request::SharedPtr req, SetProfile::Response::SharedPtr res) {
        request(*req, *res);
      }, rclcpp::ServicesQoS(), callback_group);
  timer_ = node_->create_wall_timer(std::chrono::milliseconds(50), [this] { tick(); }, callback_group);
}

void MotionProfileServer::request(const SetProfile::Request& req, SetProfile::Response& res) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!reference_->configuration().allow_profile_updates) {
    res.message = "Runtime motion-profile updates are disabled by configuration"; return;
  }
  if (runtime_->stream_enabled.load()) {
    res.message = "Disable the pose stream and confirm stop before changing profile"; return;
  }
  RuntimeProfileConfig next = requested_config_;
  ++next.revision;
  next.base_mode = req.profile.base_mode;
  next.tcp_cost_scale = req.profile.tcp_cost_scale;
  next.input_cost_scale = req.profile.input_cost_scale;
  if (!validateRuntimeProfileConfig(next, res.message)) return;
  if (!profile_->kinematics().supports(next.base_mode)) {
    res.message = "base_mode unsupported by configured chassis backend";
    return;
  }
  const auto sample = runtime_->samples.read();
  if (!runtime_->active || runtime_->stopRequested() ||
      sample.activation_epoch != runtime_->activation_epoch.load() || !fresh(sample, motionSteadyNs())) {
    res.message = "controller must be active with fresh feedback and no pending stop";
    return;
  }
  if (sample.reason != MotionStatus::NONE ||
      (sample.state != MotionStatus::IDLE &&
       !(sample.state == MotionStatus::INITIALIZING && transition_pending_))) {
    res.message = "controller must be idle; finish or cancel its motion first";
    return;
  }
  const bool changing_model = profile_->kinematics().mobile && next.base_mode != sample.profile_base_mode;
  if (changing_model && !baseStopped(sample)) {
    res.message = "base mode changes require measured standstill (<0.01 m/s, <0.02 rad/s); finish/cancel first";
    return;
  }
  ocs2::vector_t pose(7);
  for (size_t i = 0; i < 7; ++i) pose[i] = sample.pose[i];
  // Reserve all target inputs and queue a measured hold BEFORE submitting the
  // new profile. The solver captures its profile before reading the reference.
  if (!reference_->beginProfileChange(pose)) {
    res.message = "motion owns the reference; finish or cancel it before changing profile";
    return;
  }
  owns_reference_gate_ = true;
  requires_base_stop_ = changing_model;
  runtime_->profile_output_allowed = false;
  transition_pending_ = true;
  profile_submitted_ = profile_->submit(next, res.message);
  handover_failed_ = !profile_submitted_;
  if (!profile_submitted_) {
    detail_ = "profile handover failed: " + res.message;
    return;
  }
  requested_config_ = next;
  detail_ = "waiting for matching MPC policy";
  res.accepted = true;
  res.revision = next.revision;
  res.message = detail_;
}

void MotionProfileServer::tick() {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto sample = runtime_->samples.read();
  const bool healthy = runtime_->active && !runtime_->stopRequested() &&
      sample.activation_epoch == runtime_->activation_epoch.load() &&
      fresh(sample, motionSteadyNs()) && sample.reason == MotionStatus::NONE &&
      (sample.state == MotionStatus::IDLE || sample.state == MotionStatus::INITIALIZING);
  const bool ready = healthy && profile_submitted_ && !handover_failed_ &&
      sample.profile_revision == requested_config_.revision &&
      (!requires_base_stop_ || baseStopped(sample));
  runtime_->profile_output_allowed = ready;
  if (ready) {
    if (owns_reference_gate_) reference_->endProfileChange();
    owns_reference_gate_ = false;
    transition_pending_ = false;
    requires_base_stop_ = false;
    detail_ = "MPC profile applied";
  }
  ProfileStatus status;
  status.header.stamp = node_->now();
  status.requested = message(requested_config_);
  status.requested_revision = requested_config_.revision;
  status.active.base_mode = sample.profile_base_mode;
  status.active.tcp_cost_scale = sample.profile_tcp_cost_scale;
  status.active.input_cost_scale = sample.profile_input_cost_scale;
  status.active_revision = runtime_->active ? sample.profile_revision : 0;
  status.applied = ready;
  status.transition_pending = transition_pending_;
  // Do not leave a historical "applied" message visible after a stop/fault.
  status.message = !runtime_->active ? "controller inactive" :
      runtime_->stopRequested() ? "waiting for stop confirmation" :
      !fresh(sample, motionSteadyNs()) || sample.activation_epoch != runtime_->activation_epoch.load() ?
          "feedback unavailable or stale" :
      sample.reason != MotionStatus::NONE ? "controller fault; inspect motion_status" :
      requires_base_stop_ && !baseStopped(sample) ? "waiting for measured base standstill" :
      !ready && !handover_failed_ ? "waiting for matching MPC policy" : detail_;
  publisher_->publish(status);
}
}  // namespace zephyr::mpc
