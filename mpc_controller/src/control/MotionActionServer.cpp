// SPDX-License-Identifier: Apache-2.0
#include <mpc_controller/control/MotionActionServer.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>

namespace zephyr::mpc {
namespace {
bool validPose(const geometry_msgs::msg::Pose& p) {
  const double v[] = {p.position.x, p.position.y, p.position.z,
                     p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w};
  const double norm = Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z).norm();
  return std::all_of(std::begin(v), std::end(v), [](double x) { return std::isfinite(x); }) &&
      std::isfinite(norm) && norm > 1e-9;
}
const char* reasonText(uint16_t reason) {
  switch (reason) {
    case MotionStatus::NONE: return "Ready";
    case MotionStatus::TIMED_OUT: return "Motion or pose stream timed out";
    case MotionStatus::CONTROLLER_INACTIVE: return "Controller inactive";
    case MotionStatus::FEEDBACK_UNAVAILABLE: return "Measured feedback unavailable or stale";
    case MotionStatus::SOLVER_FAILED: return "MPC solve failed";
    case MotionStatus::REFERENCE_FAILED: return "Reference update failed";
    case MotionStatus::POLICY_FAILED: return "Policy or output validation failed; inspect controller log";
    case MotionStatus::COLLISION_BLOCKED: return "Collision monitor blocked execution; inspect controller log";
    default: return "Motion stopped";
  }
}
std::string uuidString(const rclcpp_action::GoalUUID& id) {
  const char* hex = "0123456789abcdef";
  std::string out;
  for (auto byte : id) { out += hex[byte >> 4]; out += hex[byte & 15]; }
  return out;
}
}  // namespace

MotionActionServer::MotionActionServer(rclcpp_lifecycle::LifecycleNode::SharedPtr node,
    std::shared_ptr<TcpReferenceManager> reference, std::shared_ptr<MotionRuntime> runtime)
    : node_(std::move(node)), reference_(std::move(reference)), runtime_(std::move(runtime)) {
  const std::array<std::string, MotionSpeeds::Count> names{
      "settle_tcp_linear_velocity", "settle_tcp_angular_velocity", "settle_joint_velocity",
      "settle_base_linear_velocity", "settle_base_angular_velocity"};
  std::map<std::string, double> configured;
  const auto read_limit = [&](const std::string& name, double fallback, bool allow_zero = false) {
    const double value = node_->has_parameter(name) ? node_->get_parameter(name).as_double() :
        node_->declare_parameter(name, fallback);
    if (!std::isfinite(value) || value < 0 || (!allow_zero && value == 0))
      throw std::invalid_argument(name + (allow_zero ? " must be finite and nonnegative" : " must be finite and positive"));
    configured.emplace(name, value);
    return value;
  };
  for (size_t i = 0; i < names.size(); ++i)
    settle_limits_[i] = read_limit(names[i], settle_limits_[i]);
  settling_parameters_callback_ = node_->add_on_set_parameters_callback(
      [configured](const std::vector<rclcpp::Parameter>& parameters) {
        rcl_interfaces::msg::SetParametersResult result; result.successful = true;
        for (const auto& p : parameters) {
          const auto it = configured.find(p.get_name());
          if (it != configured.end() && (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE ||
                                         p.as_double() != it->second)) {
            result.successful = false;
            result.reason = p.get_name() + " is initialization-only; reload the controller";
          }
        }
        return result;
      });
  const auto& config = reference_->configuration();
  runtime_->stream_mode = config.streaming();
  // A busy ordinary ROS callback must not starve a healthy 200 Hz pose source
  // until the RT watchdog expires. Keep all motion state serialized together.
  io_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  rclcpp::SubscriptionOptions stream_options;
  stream_options.callback_group = io_group_;
  { // Stable endpoints across inactive parameter updates.
    runtime_->stream_timeout_ns = static_cast<int64_t>(config.command_timeout * 1e9);
    stream_max_age_ = config.max_message_age;
    stream_start_translation_ = config.start_translation;
    stream_start_rotation_ = config.start_rotation;
    stream_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
        config.stream_topic, rclcpp::QoS(1).best_effort(),
        [this](const geometry_msgs::msg::PoseStamped& p) { streamTarget(p); }, stream_options);
    stream_service_ = node_->create_service<std_srvs::srv::SetBool>(config.stream_service,
        [this](std_srvs::srv::SetBool::Request::SharedPtr request,
               std_srvs::srv::SetBool::Response::SharedPtr response) {
          streamEnable(request->data, *response);
        }, rclcpp::ServicesQoS(), io_group_);
  }
  status_pub_ = node_->create_publisher<MotionStatus>("~/motion_status", rclcpp::QoS(1).transient_local());
  server_ = rclcpp_action::create_server<Action>(node_, "~/execute_motion",
      [this](const auto& id, auto request) { return goal(id, request); },
      [this](const std::shared_ptr<Handle> h) {
        return h == handle_ ? rclcpp_action::CancelResponse::ACCEPT : rclcpp_action::CancelResponse::REJECT;
      },
      [this](std::shared_ptr<Handle> h) { accepted(std::move(h)); },
      rcl_action_server_get_default_options(), io_group_);
  stop_service_ = node_->create_service<std_srvs::srv::Trigger>("~/stop",
      [this](std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr response) {
        if (!runtime_->active) {
          response->message = "Controller inactive; no motion accepted";
          return;
        }
        stop(MotionStatus::CANCELED, "Stopped by ~/stop");
        response->success = true;
        response->message = "Stop requested; wait for motion_status IDLE (or inspect FAULT), no resume needed";
      }, rclcpp::ServicesQoS(), io_group_);
  reconfigure_check_service_ = node_->create_service<std_srvs::srv::Trigger>("~/can_reconfigure",
      [this](std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr response) {
        response->success = !handle_ && !reserved_ && !stopping_ && runtime_->canReconfigure();
        response->message = response->success ? "Inactive, released and final hold confirmed" :
            "Reconfiguration refused: active owner, pending stop, invalid feedback or controller fault";
      }, rclcpp::ServicesQoS(), io_group_);
  timer_ = node_->create_wall_timer(std::chrono::milliseconds(50), [this] { tick(); }, io_group_);
  rclcpp::ExecutorOptions options;
  options.context = node_->get_node_base_interface()->get_context();
  io_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(options);
  io_executor_->add_callback_group(io_group_, node_->get_node_base_interface());
  io_thread_ = std::thread([this, context = options.context] {
    // Bounded waits also cover destruction before the worker's first spin:
    // cancel() alone could run before spin() resets the executor's stop flag.
    while (!io_stopping_.load() && rclcpp::ok(context))
      io_executor_->spin_once(std::chrono::milliseconds(20));
  });
}

MotionActionServer::~MotionActionServer() {
  shutdown();
}

void MotionActionServer::shutdown() {
  if (io_stopping_.exchange(true)) return;
  io_executor_->cancel();
  if (io_thread_.joinable()) io_thread_.join();
  io_executor_->remove_callback_group(io_group_);
  std::atomic_store(&timed_, std::shared_ptr<const Commit>{});
}

TimedMotion MotionActionServer::timedMotion() const {
  auto path = std::atomic_load(&timed_);
  if (!path || io_stopping_) return {};
  const auto sample = runtime_->samples.read();
  if (!runtime_->active || runtime_->stopRequested() || path->epoch != runtime_->activation_epoch ||
      !fresh(sample) || sample.state != MotionStatus::IDLE || sample.reason != MotionStatus::NONE ||
      sample.activation_epoch != path->epoch || path != std::atomic_load(&timed_))
    return {};
  return {path->goal, path->id, sample.reference_time - path->start};
}

void MotionActionServer::streamTarget(const geometry_msgs::msg::PoseStamped& p) {
  if (!runtime_->stream_mode) return;
  stream_callback_ns_ = motionSteadyNs();
  ++stream_callbacks_;
  const auto sample = runtime_->samples.read();
  // Preserve the last live decision after a latched fault: rejecting subsequent
  // messages because of that fault must not hide what preceded the timeout.
  if (!runtime_->active || sample.state == MotionStatus::FAULT) return;
  const auto reject = [this](const char* reason) { stream_decision_ = reason; };
  if (!fresh(sample)) return reject("feedback stale/invalid");
  if (sample.state != MotionStatus::IDLE) return reject("policy not ready");
  if (stopping_ || runtime_->stopRequested()) return reject("stop pending");
  if (p.header.stamp.sec < 0 || p.header.stamp.nanosec >= 1000000000U)
    return reject("invalid stamp");
  const int64_t stamp = rclcpp::Time(p.header.stamp).nanoseconds();
  const double age = (node_->now().nanoseconds() - stamp) * 1e-9;
  stream_message_age_ = age;
  if (p.header.frame_id != reference_->referenceFrame()) return reject("wrong frame");
  if (stamp <= 0 || age < -0.05 || age > stream_max_age_) return reject("message age");
  if (!validPose(p.pose)) return reject("invalid pose");
  const auto epoch = runtime_->activation_epoch.load();
  if (stream_epoch_ == epoch && stamp <= stream_target_stamp_) return reject("non-increasing stamp");
  stream_epoch_ = epoch;
  stream_target_ = p;
  stream_target_stamp_ = stamp;
  stream_target_received_ = motionSteadyNs();
  if (!runtime_->stream_enabled.load()) return reject("awaiting enable");
  if (reference_->acceptStreamingPose(p)) {
    runtime_->stream_received_ns.store(stream_target_received_);
    ++stream_commits_;
    stream_decision_ = "committed";
  } else reject("reference rejected");
}
std::string MotionActionServer::streamDiagnostics(int64_t now) const {
  std::ostringstream out;
  out << "; stream callbacks=" << stream_callbacks_ << ", commits=" << stream_commits_
      << ", callback age=" << (stream_callback_ns_ ? (now-stream_callback_ns_)*1e-9 : -1.)
      << " s, message age=" << stream_message_age_ << " s, last live decision=" << stream_decision_;
  return out.str();
}
void MotionActionServer::streamEnable(bool enable, std_srvs::srv::SetBool::Response& response) {
  if (enable && !runtime_->stream_mode) {
    response.message = "reference_input.mode is not pose_stream";
    return;
  }
  const auto sample = runtime_->samples.read();
  if (!enable) {
    // Disable is a mode-independent stop request. Entry can fail while the
    // shared controller is still on a finite-motion profile; recovery must
    // confirm its hold before handing control back. This never clears faults.
    runtime_->stream_enabled.store(false);
    stream_target_received_ = 0;
    if (!runtime_->active) {
      const auto epoch = runtime_->activation_epoch.load();
      response.success = epoch == 0 || runtime_->stopped_epoch.load() == epoch;
    } else if (!stream_disable_pending_) {
      stream_disable_pending_ = true;
      stop(MotionStatus::CANCELED, "Pose stream disabled; confirming stop");
    } else if (!stopping_ && !runtime_->stopRequested() && fresh(sample) && belowSettleLimits(sample, settle_limits_)) {
      response.success = true;
      stream_disable_pending_ = false;
    }
    if (response.success) stream_disable_pending_ = false;
    response.message = response.success ? "Pose stream gated and stop confirmed" : "Waiting for pose stream stop confirmation";
    return;
  }
  response.message = "Waiting for current policy and fresh near-current pose stream target";
  if (!runtime_->active || stopping_ || runtime_->stopRequested() || stream_disable_pending_ ||
      !fresh(sample) || sample.state != MotionStatus::IDLE ||
      stream_epoch_ != runtime_->activation_epoch.load() || stream_target_received_ <= 0 ||
      motionSteadyNs() - stream_target_received_ > runtime_->stream_timeout_ns) return;
  const auto& p = stream_target_.pose;
  const double translation = (Eigen::Vector3d(sample.pose[0], sample.pose[1], sample.pose[2]) -
      Eigen::Vector3d(p.position.x, p.position.y, p.position.z)).norm();
  const double rotation = Eigen::Quaterniond(sample.pose[6], sample.pose[3], sample.pose[4], sample.pose[5])
      .angularDistance(Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z));
  if (!runtime_->stream_enabled.load() &&
      (translation > stream_start_translation_ || rotation > stream_start_rotation_)) return;
  if (!reference_->acceptStreamingPose(stream_target_)) return;
  runtime_->stream_received_ns.store(stream_target_received_);
  runtime_->stream_enabled.store(true);
  response.success = true;
  response.message = "Pose stream tracking enabled";
}

bool MotionActionServer::fresh(const MotionSample& sample) const {
  const auto age = motionSteadyNs() - sample.received_ns;
  return sample.valid && sample.activation_epoch == runtime_->activation_epoch.load() &&
      sample.received_ns > 0 && age >= 0 && age <= 200000000;
}
bool MotionActionServer::belowSettleLimits(const MotionSample& sample, const SpeedLimits& limits) const {
  if (!sample.speeds.valid) return false;
  if (!std::isfinite(sample.gripper_speed) || sample.gripper_speed < 0 || sample.gripper_speed > 0.02) return false;
  for (size_t i = 0; i < limits.size(); ++i)
    if (!std::isfinite(sample.speeds.values[i]) || sample.speeds.values[i] < 0 ||
        sample.speeds.values[i] > limits[i]) return false;
  return true;
}
geometry_msgs::msg::PoseStamped MotionActionServer::actual(const MotionSample& s) const {
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = reference_->referenceFrame();
  p.header.stamp = rclcpp::Time(s.stamp_ns);
  p.pose.position.x = s.pose[0]; p.pose.position.y = s.pose[1]; p.pose.position.z = s.pose[2];
  p.pose.orientation.x = s.pose[3]; p.pose.orientation.y = s.pose[4];
  p.pose.orientation.z = s.pose[5]; p.pose.orientation.w = s.pose[6];
  return p;
}
rclcpp_action::GoalResponse MotionActionServer::goal(
    const rclcpp_action::GoalUUID&, std::shared_ptr<const Action::Goal> g) {
  const auto reject = [this](const char* why) {
    RCLCPP_WARN(node_->get_logger(), "Motion rejected: %s", why);
    return rclcpp_action::GoalResponse::REJECT;
  };
  if (runtime_->stream_mode) return reject("pose stream instance does not accept finite Actions");
  if (reserved_ || handle_ || runtime_->stopRequested()) return reject("another motion owns the controller");
  const auto sample = runtime_->samples.read();
  if (!runtime_->active || sample.state != MotionStatus::IDLE || !fresh(sample))
    return reject("controller is inactive, stopping, initializing, faulted or has stale feedback");
  const double values[] = {g->speed_scale, g->position_tolerance, g->orientation_tolerance,
                          g->settle_time};
  if (!std::all_of(std::begin(values), std::end(values), [](double x) { return std::isfinite(x) && x > 0; }) ||
      g->speed_scale > 1 || g->orientation_tolerance > M_PI ||
      !std::isfinite(g->timeout) || g->timeout < 0 ||
      (g->timeout > 0 && g->timeout <= g->settle_time))
    return reject("invalid speed scale, tolerance, settle time or timeout");
  const auto& axis = g->arrival_axis;
  const Eigen::Vector3d arrival_axis(axis.x, axis.y, axis.z);
  const double norm = arrival_axis.norm();
  if (!arrival_axis.allFinite() || !std::isfinite(norm) ||
      (norm != 0. && std::abs(norm - 1.) > 1e-6) ||
      !std::isfinite(g->axial_tolerance_negative) || g->axial_tolerance_negative < 0. ||
      !std::isfinite(g->axial_tolerance_positive) || g->axial_tolerance_positive < 0. ||
      (norm == 0. && (g->axial_tolerance_negative != 0. || g->axial_tolerance_positive != 0.)) ||
      !std::all_of(g->arrival_speed_limits.begin(), g->arrival_speed_limits.end(),
                   [](double v) { return std::isfinite(v) && v >= 0.; }))
    return reject("invalid per-goal arrival criteria");
  if (g->mode == Action::Goal::POSE) {
    if (!g->waypoints.empty() || !validPose(g->target.pose)) return reject("invalid pose goal");
  } else if (g->mode == Action::Goal::PATH || g->mode == Action::Goal::CONTINUOUS_PATH || g->mode == Action::Goal::TIMED_PATH) {
    const size_t capacity = g->mode == Action::Goal::TIMED_PATH ? 10000 : 1000;
    if (g->waypoints.empty() || g->waypoints.size() > capacity) return reject("path is empty or exceeds sample capacity");
    for (const auto& p : g->waypoints) if (!validPose(p.pose)) return reject("invalid path pose");
  } else if (g->mode == Action::Goal::RELATIVE) {
    if (!g->waypoints.empty()) return reject("relative goal cannot also contain a path");
    const auto& t = g->relative.twist;
    const double v[] = {t.linear.x, t.linear.y, t.linear.z, t.angular.x, t.angular.y, t.angular.z};
    if (!std::all_of(std::begin(v), std::end(v), [](double x) { return std::isfinite(x); }))
      return reject("nonfinite relative motion");
  } else return reject("unknown motion mode");
  std::string error;
  if (!reference_->validateTimedGoal(*g, error)) return reject(error.c_str());
  if (!reference_->validateWholeBodyGoal(*g, error)) return reject(error.c_str());
  if (!reference_->claimMotion()) return reject("reference ownership unavailable");
  reserved_ = true;
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}
void MotionActionServer::accepted(std::shared_ptr<Handle> handle) {
  handle_ = std::move(handle);
  activation_epoch_ = runtime_->activation_epoch.load();
  stopping_ = false;
  started_ns_ = motionSteadyNs();
  settled_ns_ = 0;
  reason_ = MotionStatus::NONE;
  message_ = "Executing";
  position_error_ = orientation_error_ = std::numeric_limits<double>::infinity();
  base_errors_ = {0, 0};
  arrival_limits_ = settle_limits_;
  const auto& limits = handle_->get_goal()->arrival_speed_limits;
  for (size_t i = 0; i < limits.size(); ++i) if (limits[i] > 0.) arrival_limits_[i] = limits[i];
  const auto sample = runtime_->samples.read();
  const auto pose = Eigen::Map<const Eigen::Matrix<double, 7, 1>>(sample.pose.data()).eval();
  if (!runtime_->active || sample.state != MotionStatus::IDLE || !fresh(sample) ||
      !reference_->startMotion(*handle_->get_goal(), pose, target_, end_time_, message_,
          Eigen::Map<const Eigen::VectorXd>(sample.whole_body_state.data(), sample.whole_body_size))) {
    reason_ = MotionStatus::INVALID_GOAL;
    if (message_ == "Executing") message_ = "Controller stopped before goal acceptance";
    finish(false, sample);  // No motion reference was committed.
    return;
  }
  const auto& g = *handle_->get_goal();
  if (g.mode == Action::Goal::TIMED_PATH && !g.whole_body_references.empty()) {
    // TIMED_PATH is committed without retiming. Keep the immutable action
    // payload, not a second copy of all TCP and joint samples.
    std::atomic_store(&timed_, std::make_shared<const Commit>(Commit{
        handle_->get_goal(), uuidString(handle_->get_goal_id()),
        end_time_ - g.time_from_start.back(), activation_epoch_}));
  }
  const double reference_duration = std::max(0.0, end_time_ - sample.reference_time);
  timeout_seconds_ = motionTimeoutSeconds(g.timeout, reference_duration, g.settle_time);
  RCLCPP_INFO(node_->get_logger(), "Motion %s accepted: reference %.3f s, deadline %.3f s (%s)",
              uuidString(handle_->get_goal_id()).c_str(), reference_duration, timeout_seconds_,
              g.timeout == 0 ? "automatic" : "explicit");
}
void MotionActionServer::stop(uint16_t reason, const std::string& message) {
  std::atomic_store(&timed_, std::shared_ptr<const Commit>{});
  runtime_->stream_enabled.store(false);
  stream_target_received_ = 0;
  if (stopping_) return;
  if (!handle_) activation_epoch_ = runtime_->activation_epoch.load();
  stopping_ = true;
  reason_ = reason;
  message_ = message;
  stopped_ns_ = motionSteadyNs();
  stop_token_ = runtime_->stop_request.fetch_add(1) + 1;
  // The control loop is the sole TargetSession writer: it closes admission on
  // its next cycle, holds output, then resets the reference before reopening.
  RCLCPP_INFO(node_->get_logger(), "Motion stopping: %s", message.c_str());
}
void MotionActionServer::finish(bool success, const MotionSample& sample) {
  std::atomic_store(&timed_, std::shared_ptr<const Commit>{});
  auto result = std::make_shared<Action::Result>();
  result->success = success;
  result->reason = reason_;
  result->message = success ? "Measured TCP, requested base pose and optional gripper settled at target" : message_;
  result->actual = actual(sample);
  result->position_error = position_error_;
  result->orientation_error = orientation_error_;
  result->base_position_error = base_errors_[0];
  result->base_yaw_error = base_errors_[1];
  reference_->releaseMotion();
  if (stopping_) runtime_->stop_release.store(stop_token_);
  if (handle_->is_canceling()) handle_->canceled(result);
  else if (success) handle_->succeed(result);
  else handle_->abort(result);
  RCLCPP_INFO(node_->get_logger(), "Motion finished: %s", result->message.c_str());
  handle_.reset();
  reserved_ = stopping_ = false;
}
void MotionActionServer::tick() {
  auto sample = runtime_->samples.read();
  const auto now = motionSteadyNs();
  if (runtime_->stream_mode && runtime_->stream_enabled.load() &&
      (!runtime_->active || !fresh(sample) || sample.state == MotionStatus::FAULT ||
       stream_epoch_ != runtime_->activation_epoch.load())) {
    stop(sample.reason ? sample.reason : MotionStatus::FEEDBACK_UNAVAILABLE, "Pose stream feedback/policy lost");
  }
  MotionStatus status;
  status.header.stamp = node_->now();
  status.header.frame_id = reference_->referenceFrame();
  status.actual = actual(sample);
  status.feedback_valid = fresh(sample);
  status.state = runtime_->active ? sample.state : MotionStatus::INACTIVE;
  status.reason = runtime_->active ? sample.reason : MotionStatus::CONTROLLER_INACTIVE;
  if (runtime_->active && !fresh(sample)) {
    // A retired epoch is not this activation's feedback. Allow only the same
    // 200 ms freshness budget to receive its first RT sample; admission stays
    // closed. Invalid feedback from the current epoch remains an immediate fault.
    const auto since_activation = now - runtime_->activated_ns.load();
    const bool awaiting_first = sample.activation_epoch != runtime_->activation_epoch.load() &&
        since_activation >= 0 && since_activation <= 200000000;
    status.state = awaiting_first ? MotionStatus::INITIALIZING : MotionStatus::FAULT;
    status.reason = awaiting_first ? MotionStatus::NONE : MotionStatus::FEEDBACK_UNAVAILABLE;
  }
  status.message = status.state == MotionStatus::INITIALIZING && status.reason == MotionStatus::NONE ?
      "Initializing reference and waiting for a valid MPC policy" : reasonText(status.reason);
  if (runtime_->stream_enabled.load() && status.state == MotionStatus::IDLE)
    status.message += streamDiagnostics(now);
  if (handle_) {
    status.goal_id = uuidString(handle_->get_goal_id());
    const auto& g = *handle_->get_goal();
    if (handle_->is_canceling()) stop(MotionStatus::CANCELED, "Canceled by client");
    if (!runtime_->active || runtime_->activation_epoch.load() != activation_epoch_)
      stop(MotionStatus::CONTROLLER_INACTIVE, reasonText(MotionStatus::CONTROLLER_INACTIVE));
    else if (!fresh(sample)) stop(MotionStatus::FEEDBACK_UNAVAILABLE, reasonText(MotionStatus::FEEDBACK_UNAVAILABLE));
    else if (sample.state != MotionStatus::IDLE && !stopping_) {
      const auto code = sample.reason ? sample.reason : MotionStatus::REFERENCE_FAILED;
      stop(code, reasonText(code));
    }
    else if (!stopping_ && !reference_->motionSessionValid())
      stop(MotionStatus::REFERENCE_FAILED, "Reference session changed; old motion cannot resume");
    if ((now - started_ns_) * 1e-9 >= timeout_seconds_) stop(MotionStatus::TIMED_OUT, "Motion deadline exceeded");

    if (fresh(sample)) {
      base_errors_ = reference_->wholeBodyErrors(
          Eigen::Map<const Eigen::VectorXd>(sample.whole_body_state.data(), sample.whole_body_size));
      const auto& p = target_.pose;
      position_error_ = (Eigen::Vector3d(sample.pose[0], sample.pose[1], sample.pose[2]) -
                         Eigen::Vector3d(p.position.x, p.position.y, p.position.z)).norm();
      orientation_error_ = Eigen::Quaterniond(sample.pose[6], sample.pose[3], sample.pose[4], sample.pose[5])
          .angularDistance(Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z));
    }
    if (!stopping_) {
      const auto& target = target_.pose.position;
      const Eigen::Vector3d error(sample.pose[0]-target.x, sample.pose[1]-target.y, sample.pose[2]-target.z);
      Eigen::Vector3d axis(g.arrival_axis.x, g.arrival_axis.y, g.arrival_axis.z);
      if (axis.squaredNorm() > 0.) axis.normalize();
      const double axial = axis.dot(error);
      const bool position_reached = axis.squaredNorm() > 0. ?
          ((error - axial*axis).norm() <= g.position_tolerance &&
           axial >= -g.axial_tolerance_negative && axial <= g.axial_tolerance_positive) :
          position_error_ <= g.position_tolerance;
      const bool at_target = sample.reference_time >= end_time_ && position_reached &&
          orientation_error_ <= g.orientation_tolerance &&
          (g.base_position_weight == 0 || base_errors_[0] <= g.base_position_tolerance) &&
          (g.base_yaw_weight == 0 || base_errors_[1] <= g.base_yaw_tolerance);
      const bool gripper_arrived = reference_->gripperAtTarget(
          Eigen::Map<const Eigen::VectorXd>(sample.whole_body_state.data(), sample.whole_body_size), sample.gripper_speed);
      const bool arrived = at_target && belowSettleLimits(sample, arrival_limits_) && gripper_arrived;
      if (!arrived) settled_ns_ = 0;
      else if (!settled_ns_) settled_ns_ = sample.received_ns;
      status.state = at_target ? MotionStatus::SETTLING : MotionStatus::EXECUTING;
      status.message = arrived ? "Waiting for stable measured arrival and low whole-body speed" : "Executing";
      if (at_target && !arrived) {
        std::ostringstream detail;
        detail << "TCP/base at target; waiting for gripper/low measured speeds [TCP m/s, TCP rad/s, joint rad/s, base m/s, base rad/s]:";
        for (double speed : sample.speeds.values) detail << ' ' << speed;
        detail << " valid=" << sample.speeds.valid << " gripper_arrived=" << gripper_arrived
               << " gripper_speed=" << sample.gripper_speed;
        status.message = detail.str();
      }
      if (settled_ns_ && (sample.received_ns - settled_ns_) * 1e-9 >= g.settle_time) finish(true, sample);
    }
  }
  // Shared stop confirmation for finite Actions AND continuous topic commands.
  // A stop never clears a fault and never releases inputs before a hold write.
  if (stopping_) {
    status.state = MotionStatus::STOPPING;
    status.reason = reason_;
    status.message = message_;
    const bool lifecycle_stopped = activation_epoch_ != 0 &&
        runtime_->stopped_epoch.load() == activation_epoch_;
    if (lifecycle_stopped || (sample.stop_ack >= stop_token_ && sample.received_ns >= stopped_ns_)) {
      if (handle_) finish(false, sample);
      else {
        runtime_->stop_release.store(stop_token_);
        stopping_ = false;
      }
    } else if (now - stopped_ns_ > 2000000000LL) {
      status.reason = MotionStatus::STOP_UNCONFIRMED;
      status.message = "Waiting for control-loop stop acknowledgement; inputs remain blocked";
    }
  }
  if (handle_) {
    status.position_error = position_error_;
    status.orientation_error = orientation_error_;
    auto feedback = std::make_shared<Action::Feedback>();
    feedback->state = status.state;
    feedback->actual = status.actual;
    feedback->target = target_;
    feedback->position_error = position_error_;
    feedback->orientation_error = orientation_error_;
    feedback->elapsed = (now - started_ns_) * 1e-9;
    feedback->base_position_error = base_errors_[0];
    feedback->base_yaw_error = base_errors_[1];
    handle_->publish_feedback(feedback);
  }
  if (status.state == MotionStatus::FAULT && status.reason == MotionStatus::TIMED_OUT && runtime_->stream_mode) {
    const double age = (now - runtime_->stream_received_ns.load()) * 1e-9;
    status.message = "Pose stream timed out: target gap at fault=" +
        std::to_string(runtime_->stream_expired_age_ns.load() * 1e-9) +
        " s, limit=" + std::to_string(runtime_->stream_timeout_ns * 1e-9) +
        " s, current accepted target age=" + std::to_string(age) + " s" + streamDiagnostics(now);
  }
  if (status.state == MotionStatus::FAULT) {
    if (!reported_fault_ || reported_fault_reason_ != status.reason)
      RCLCPP_ERROR(node_->get_logger(), "Controller fault reason=%u: %s", status.reason, status.message.c_str());
    reported_fault_ = true;
    reported_fault_reason_ = status.reason;
  } else {
    reported_fault_ = false;
  }
  status_pub_->publish(status);
}
}  // namespace zephyr::mpc
