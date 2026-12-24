// SPDX-License-Identifier: Apache-2.0
#include <mpc_controller/control/MotionActionServer.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace zephyr::mpc {
namespace {
constexpr int64_t feedback_timeout_ns = 200000000;
// Two 50 ms measured-motion windows. Only distinct feedback timestamps
// can advance this check, never the number of SetBool requests.
constexpr int64_t quiet_window_ns = 100000000;
std::string speedDetail(const MotionSample& sample, const MotionSample::SpeedLimits& limits) {
  constexpr const char* names[] = {"tcp_m_s", "tcp_rad_s", "joint_rad_s", "base_m_s", "base_rad_s"};
  std::ostringstream out;
  out << "speeds_valid=" << sample.speeds.valid;
  const auto field = [&](const char* name, double value, double limit) {
    out << ' ' << name << '=' << value << '/' << limit;
    if (!std::isfinite(value) || value < 0 || value > limit) out << "(FAIL)";
  };
  for (size_t i = 0; i < limits.size(); ++i) field(names[i], sample.speeds.values[i], limits[i]);
  field("gripper_per_s", sample.gripper_speed, 0.02);
  return out.str();
}
const char* feedbackIssue(const MotionSample& sample, uint64_t epoch, int64_t now,
                          int64_t max_age_ns = feedback_timeout_ns) {
  if (!sample.valid) return "invalid feedback";
  if (sample.activation_epoch != epoch) return "feedback from another activation";
  if (sample.received_ns <= 0) return "missing feedback receipt";
  if (now < sample.received_ns) return "future feedback receipt";
  if (now - sample.received_ns > max_age_ns) return "stale feedback";
  return nullptr;
}
const char* stateName(uint8_t state) {
  switch (state) {
    case MotionStatus::INACTIVE: return "INACTIVE";
    case MotionStatus::INITIALIZING: return "INITIALIZING";
    case MotionStatus::IDLE: return "IDLE";
    case MotionStatus::EXECUTING: return "EXECUTING";
    case MotionStatus::SETTLING: return "SETTLING";
    case MotionStatus::STOPPING: return "STOPPING";
    case MotionStatus::PAUSED: return "PAUSED";
    case MotionStatus::FAULT: return "FAULT";
    default: return "UNKNOWN";
  }
}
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
  auto& limits = runtime_->samples.settle_limits;
  for (size_t i = 0; i < names.size(); ++i)
    limits[i] = read_limit(names[i], limits[i]);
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
  // Each server owns a dedicated I/O thread. Keep the throttle local to that
  // thread, separate from every other controller and from the RT loop.
  static thread_local std::string_view warned_reason;
  static thread_local int64_t warned_ns = 0;
  const bool stream_mode = runtime_->stream_mode.load();
  const auto sample = runtime_->samples.read();
  if (!enable) {
    warned_reason = {};
    // Disable is a mode-independent stop request. Entry can fail while the
    // shared controller is still on a finite-motion profile; recovery must
    // confirm its hold before handing control back. This never clears faults.
    runtime_->stream_enabled.store(false);
    stream_target_received_ = 0;
    if (!runtime_->active) {
      const auto epoch = runtime_->activation_epoch.load();
      response.success = epoch == 0 || runtime_->stopped_epoch.load() == epoch;
      if (response.success && stopping_) updateStop(sample, motionSteadyNs());
      response.message = response.success ? "Inactive, lifecycle hold confirmed" :
                                            "Inactive, lifecycle hold not confirmed";
      return;
    }
    // Attach to an existing timeout hold. Do not release and reset the MPC
    // between the Action result and the BT's independent standstill check.
    stream_disable_pending_ = true;
    if (!stopping_) stop(MotionStatus::CANCELED, "Pose stream disabled; confirming stop");
    // A delayed BT request may need a new token after standalone release.
    // Still require healthy feedback and keep the hold through handoff.
    if (!stream_mode && last_timeout_epoch_ && last_timeout_epoch_ == activation_epoch_)
      deadline_hold_ = true;
    const auto now = motionSteadyNs();
    updateStop(sample, now);
    if (stopping_ && !handle_ && quiet_ns_ >= quiet_window_ns &&
        runtime_->active && runtime_->activation_epoch.load() == activation_epoch_) {
      if (deadline_hold_ && !stream_mode) handoff_epoch_.store(activation_epoch_, std::memory_order_release);
      response.success = true;
      response.message = "Pose stream gated and measured stop confirmed";
      RCLCPP_INFO(node_->get_logger(), "%s: %s", response.message.c_str(), stopDetail(sample, now).c_str());
      releaseStop();
    } else {
      response.message = "Waiting for pose stream stop confirmation: " + stopDetail(sample, now);
    }
    return;
  }
  // Report the first failed gate and the same snapshots used for admission.
  // Target callbacks stay silent, including while a client is retrying enable.
  const bool active = runtime_->active.load();
  const bool stop_requested = runtime_->stopRequested();
  const auto feedback_now = motionSteadyNs();
  const char* feedback_issue = feedbackIssue(sample, runtime_->activation_epoch.load(), feedback_now);
  // Validate the cached target against the activation again after checking feedback.
  const auto epoch = runtime_->activation_epoch.load();
  const auto now = motionSteadyNs();
  const auto target_age = now - stream_target_received_;
  const bool comparable = !feedback_issue && stream_target_received_ > 0 && stream_epoch_ == epoch;
  const auto& p = stream_target_.pose;
  const double translation = comparable ? (Eigen::Vector3d(sample.pose[0], sample.pose[1], sample.pose[2]) -
      Eigen::Vector3d(p.position.x, p.position.y, p.position.z)).norm() : std::numeric_limits<double>::infinity();
  const double rotation = comparable ? Eigen::Quaterniond(sample.pose[6], sample.pose[3], sample.pose[4], sample.pose[5])
      .angularDistance(Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z))
      : std::numeric_limits<double>::infinity();
  const auto reject = [&](const char* reason) {
    std::ostringstream out;
    out << "Pose stream enable rejected: " << reason
        << "; state=" << stateName(sample.state) << " reason=" << sample.reason
        << " active=" << active << " stopping=" << stopping_ << " stop_requested=" << stop_requested
        << " disable_pending=" << stream_disable_pending_ << " epoch=" << epoch
        << " feedback_epoch=" << sample.activation_epoch << " feedback_valid=" << sample.valid
        << " feedback_age_s=" << (sample.received_ns > 0 ? (feedback_now - sample.received_ns) * 1e-9 : -1.)
        << " feedback_limit_s=" << feedback_timeout_ns * 1e-9
        << " target_epoch=" << stream_epoch_
        << " target_age_s=" << (stream_target_received_ > 0 ? target_age * 1e-9 : -1.)
        << " target_limit_s=" << runtime_->stream_timeout_ns * 1e-9
        << " message_limit_s=" << stream_max_age_;
    if (comparable) out << " translation_m=" << translation << " rotation_rad=" << rotation;
    else out << " pose_error=unavailable";
    out << " translation_limit_m=" << stream_start_translation_ << " rotation_limit_rad=" << stream_start_rotation_
        << streamDiagnostics(now);
    response.message = out.str();
    const int64_t interval = warned_reason == reason ? 1000000000 : 250000000;
    if (warned_reason.empty() || now - warned_ns >= interval) {
      warned_reason = reason;  // All rejection reasons are string literals.
      warned_ns = now;
      RCLCPP_WARN(node_->get_logger(), "%s", response.message.c_str());
    }
  };
  if (!stream_mode) return reject("reference_input.mode is not pose_stream");
  if (!active) return reject("controller inactive");
  if (stopping_) return reject("stop in progress");
  if (stop_requested) return reject("stop requested");
  if (feedback_issue) return reject(feedback_issue);
  if (sample.state != MotionStatus::IDLE) return reject("controller not IDLE");
  if (stream_target_received_ <= 0) return reject("no accepted target");
  if (stream_epoch_ != epoch) return reject("target from another activation");
  if (target_age > runtime_->stream_timeout_ns) return reject("stale target");
  if (!runtime_->stream_enabled.load()) {
    if (translation > stream_start_translation_) return reject("start translation exceeds limit");
    if (rotation > stream_start_rotation_) return reject("start rotation exceeds limit");
  }
  if (!reference_->acceptStreamingPose(stream_target_)) return reject("reference rejected target");
  runtime_->stream_received_ns.store(stream_target_received_);
  runtime_->stream_enabled.store(true);
  warned_reason = {};
  response.success = true;
  response.message = "Pose stream tracking enabled";
  RCLCPP_INFO(node_->get_logger(), "%s: epoch=%lu target_age_s=%.6f translation_m=%.6f rotation_rad=%.6f",
      response.message.c_str(), static_cast<unsigned long>(epoch), target_age * 1e-9, translation, rotation);
}

bool MotionActionServer::fresh(const MotionSample& sample) const {
  const auto now = motionSteadyNs();
  return feedbackIssue(sample, runtime_->activation_epoch.load(), now) == nullptr;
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
  if (reserved_ || handle_ || stopping_ || runtime_->stopRequested() ||
      holdingForHandoff(runtime_->activation_epoch.load())) return reject("another motion owns the controller");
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
  last_timeout_epoch_ = 0;
  stopping_ = false;
  started_ns_ = motionSteadyNs();
  settled_ns_ = 0;
  last_arrival_failure_.clear();
  last_arrival_failure_ns_ = 0;
  reason_ = MotionStatus::NONE;
  message_ = "Executing";
  position_error_ = orientation_error_ = std::numeric_limits<double>::infinity();
  base_errors_ = {0, 0};
  arrival_limits_ = runtime_->samples.settle_limits;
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
  deadline_hold_ = handle_ && reason == MotionStatus::TIMED_OUT;
  quiet_ns_ = last_stop_error_ns_ = 0;
  stopping_ = true;
  reason_ = reason;
  message_ = message;
  last_hold_ack_ns_ = stopped_ns_ = motionSteadyNs();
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
  if (handle_->is_canceling()) handle_->canceled(result);
  else if (success) handle_->succeed(result);
  else handle_->abort(result);
  RCLCPP_INFO(node_->get_logger(), "Motion finished: %s", result->message.c_str());
  handle_.reset();
  reserved_ = false;
}
void MotionActionServer::releaseStop() {
  runtime_->stop_release.store(stop_token_);
  stopping_ = stream_disable_pending_ = deadline_hold_ = false;
  quiet_ns_ = 0;
}

void MotionActionServer::updateStop(const MotionSample& sample, int64_t now) {
  const bool retired = activation_epoch_ && runtime_->stopped_epoch.load() == activation_epoch_;
  const bool held = sample.activation_epoch == activation_epoch_ &&
      sample.stop_ack == stop_token_ && sample.received_ns >= stopped_ns_;
  if (held) last_hold_ack_ns_ = sample.received_ns;
  if (retired || held) {
    if (handle_) {
      finish(false, sample);
      if (deadline_hold_) {
        last_timeout_epoch_ = activation_epoch_;
        timeout_result_ns_ = motionSteadyNs();
      }
    }
    // A regular cancel or standalone ~/stop keeps its ACK-only contract.
    if (retired || (!deadline_hold_ && !stream_disable_pending_)) {
      releaseStop();
      return;
    }
  }
  const auto quiet_start = runtime_->samples.quietSince();
  if (!held || !runtime_->active || !quiet_start || quiet_start > sample.received_ns ||
      feedbackIssue(sample, runtime_->activation_epoch.load(), now, MotionSamples::max_gap_ns) ||
      (deadline_hold_ && sample.reason != MotionStatus::NONE) ||
      !sample.belowSettleLimits(runtime_->samples.settle_limits)) {
    quiet_ns_ = 0;
    return;
  }
  // The RT writer tracks interruptions, even between two service polls.
  quiet_ns_ = sample.received_ns - quiet_start;
  // Other finite-action clients may never ask for a controller handoff.
  // Keep holding through the BT response interval, then release only at rest.
  if (!stream_disable_pending_ && quiet_ns_ >= quiet_window_ns &&
      now - timeout_result_ns_ >= 400000000) releaseStop();
}

std::string MotionActionServer::stopDetail(const MotionSample& sample, int64_t now) const {
  std::ostringstream out;
  const auto issue = feedbackIssue(sample, activation_epoch_, now, MotionSamples::max_gap_ns);
  out << "epoch=" << activation_epoch_ << " feedback_epoch=" << sample.activation_epoch
      << " hold_ack=" << sample.stop_ack << '/' << stop_token_
      << " feedback=" << (issue ? issue : "fresh")
      << " age_ms=" << (sample.received_ns ? (now - sample.received_ns) * 1e-6 : -1.)
      << " state=" << stateName(sample.state) << " reason=" << sample.reason
      << " quiet_ms=" << quiet_ns_ * 1e-6 << '/' << quiet_window_ns * 1e-6
      << " elapsed_ms=" << (now - stopped_ns_) * 1e-6 << ' '
      << speedDetail(sample, runtime_->samples.settle_limits);
  return out.str();
}
void MotionActionServer::tick() {
  auto sample = runtime_->samples.read();
  // Activation can complete while this callback is already running. Read
  // its timestamp before sampling the clock, or an old sample may be marked
  // FAULT on the very first tick because the computed age was negative.
  const bool active = runtime_->active.load();
  const auto epoch = runtime_->activation_epoch.load();
  const auto activated_ns = runtime_->activated_ns.load();
  const auto now = motionSteadyNs();
  const auto issue = feedbackIssue(sample, epoch, now);
  if (runtime_->stream_mode && runtime_->stream_enabled.load() &&
      (!runtime_->active || !fresh(sample) || sample.state == MotionStatus::FAULT ||
       stream_epoch_ != runtime_->activation_epoch.load())) {
    stop(sample.reason ? sample.reason : MotionStatus::FEEDBACK_UNAVAILABLE, "Pose stream feedback/policy lost");
  }
  MotionStatus status;
  status.header.stamp = node_->now();
  status.header.frame_id = reference_->referenceFrame();
  status.actual = actual(sample);
  status.feedback_valid = !issue;
  status.state = active ? sample.state : MotionStatus::INACTIVE;
  status.reason = active ? sample.reason : MotionStatus::CONTROLLER_INACTIVE;
  if (active && issue) {
    // A retired epoch is not this activation's feedback. Allow only the same
    // 200 ms freshness budget to receive its first RT sample; admission stays
    // closed. Invalid feedback from the current epoch remains an immediate fault.
    const auto since_activation = now - activated_ns;
    const bool awaiting_first = sample.activation_epoch != epoch &&
        since_activation >= 0 && since_activation <= feedback_timeout_ns;
    status.state = awaiting_first ? MotionStatus::INITIALIZING : MotionStatus::FAULT;
    status.reason = awaiting_first ? MotionStatus::NONE : MotionStatus::FEEDBACK_UNAVAILABLE;
  }
  status.message = status.state == MotionStatus::INITIALIZING && status.reason == MotionStatus::NONE ?
      "Initializing reference and waiting for a valid MPC policy" : reasonText(status.reason);
  if (status.state == MotionStatus::STOPPING && status.reason == MotionStatus::NONE && holdingForHandoff(epoch))
    status.message = "Holding for controller handoff";
  if (issue && status.reason == MotionStatus::FEEDBACK_UNAVAILABLE) {
    std::ostringstream detail;
    detail << status.message << ": " << issue << " epoch=" << epoch
           << " feedback_epoch=" << sample.activation_epoch
           << " active_ms=" << (now - activated_ns) * 1e-6
           << " age_ms=" << (sample.received_ns ? (now - sample.received_ns) * 1e-6 : -1.)
           << " limit_ms=" << feedback_timeout_ns * 1e-6;
    status.message = detail.str();
  }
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
      const bool directional = axis.squaredNorm() > 0.;
      const double radial = directional ? (error - axial*axis).norm() : position_error_;
      const bool position_reached = radial <= g.position_tolerance;
      const bool axial_reached = !directional ||
          (axial >= -g.axial_tolerance_negative && axial <= g.axial_tolerance_positive);
      const bool reference_done = sample.reference_time >= end_time_;
      const bool orientation_reached = orientation_error_ <= g.orientation_tolerance;
      const bool base_reached = g.base_position_weight == 0 || base_errors_[0] <= g.base_position_tolerance;
      const bool yaw_reached = g.base_yaw_weight == 0 || base_errors_[1] <= g.base_yaw_tolerance;
      const bool at_target = reference_done && position_reached && axial_reached &&
          orientation_reached && base_reached && yaw_reached;
      const bool gripper_arrived = reference_->gripperAtTarget(
          Eigen::Map<const Eigen::VectorXd>(sample.whole_body_state.data(), sample.whole_body_size), sample.gripper_speed);
      const bool slow = sample.belowSettleLimits(arrival_limits_);
      const bool arrived = at_target && slow && gripper_arrived;
      const double elapsed = (now - started_ns_) * 1e-9;
      const bool deadline = elapsed >= timeout_seconds_;
      const auto details = [&] {
        std::ostringstream out;
        out << "not_met=[";
        if (!reference_done) out << " reference_time";
        if (!position_reached) out << " position";
        if (!axial_reached) out << " axial";
        if (!orientation_reached) out << " orientation";
        if (!base_reached) out << " base_position";
        if (!yaw_reached) out << " base_yaw";
        if (!gripper_arrived) out << " gripper";
        if (!slow) out << " speed";
        if (!settled_ns_ || (sample.received_ns - settled_ns_) * 1e-9 < g.settle_time)
          out << " settle_time";
        else if (deadline && arrived)
          out << " deadline";
        out << " ] ref_s_to_end=" << end_time_ - sample.reference_time
            << (directional ? " radial_m=" : " position_m=") << radial << '/' << g.position_tolerance
            << " orientation_rad=" << orientation_error_ << '/' << g.orientation_tolerance;
        if (directional) out << " axial_m=" << axial << " range=[" << -g.axial_tolerance_negative
                             << ',' << g.axial_tolerance_positive << ']';
        if (g.base_position_weight) out << " base_m=" << base_errors_[0] << '/' << g.base_position_tolerance;
        if (g.base_yaw_weight) out << " base_yaw_rad=" << base_errors_[1] << '/' << g.base_yaw_tolerance;
        out << " gripper_arrived=" << gripper_arrived << ' ' << speedDetail(sample, arrival_limits_);
        return out.str();
      };
      if (!arrived && !deadline) {
        last_arrival_failure_ = details();
        last_arrival_failure_ns_ = sample.received_ns;
      }
      if (!arrived) settled_ns_ = 0;
      else if (!settled_ns_) settled_ns_ = sample.received_ns;
      status.state = at_target ? MotionStatus::SETTLING : MotionStatus::EXECUTING;
      status.message = arrived ? "Waiting for stable measured arrival and low whole-body speed" : "Executing";
      if (at_target && !arrived && !deadline)
        status.message = "TCP/base at target; waiting for gripper/low measured speeds: " + last_arrival_failure_;
      if (deadline) {
        // Capture the decision sample before hold feedback changes the final pose.
        std::ostringstream out;
        out << "Motion deadline exceeded: elapsed_s=" << elapsed << '/' << timeout_seconds_
            << " settled_s=" << (settled_ns_ ? (sample.received_ns - settled_ns_) * 1e-9 : 0.)
            << '/' << g.settle_time << ' ' << details();
        if (arrived && last_arrival_failure_ns_)
          out << " last_interruption_age_s=" << (now - last_arrival_failure_ns_) * 1e-9
              << " previous_" << last_arrival_failure_;
        stop(MotionStatus::TIMED_OUT, out.str());
      } else if (settled_ns_ && (sample.received_ns - settled_ns_) * 1e-9 >= g.settle_time) {
        finish(true, sample);
      }
    }
  }
  // Shared stop confirmation for finite Actions AND continuous topic commands.
  // A stop never clears a fault and never releases inputs before a hold write.
  if (stopping_) {
    const auto live_reason = status.reason;
    status.state = MotionStatus::STOPPING;
    status.reason = reason_;
    status.message = message_;
    updateStop(sample, now);
    if (stopping_ && now - last_hold_ack_ns_ > 2000000000LL) {
      status.reason = MotionStatus::STOP_UNCONFIRMED;
      status.message = "Waiting for control-loop stop acknowledgement; inputs remain blocked: " +
          stopDetail(sample, now);
      if (now - last_stop_error_ns_ >= 1000000000) {
        RCLCPP_ERROR(node_->get_logger(), "%s", status.message.c_str());
        last_stop_error_ns_ = now;
      }
    } else if (stopping_ && sample.stop_ack == stop_token_) {
      status.message = "Holding for measured standstill: " + stopDetail(sample, now);
    }
    // Keep the original Action result, but report current faults during the
    // hold. A missing stop acknowledgement still has its own deadline.
    if (stopping_ && active && epoch == activation_epoch_ &&
        live_reason != MotionStatus::NONE && status.reason != MotionStatus::STOP_UNCONFIRMED) {
      status.state = MotionStatus::FAULT;
      status.reason = live_reason;
      status.message = std::string(reasonText(live_reason)) + ": " + stopDetail(sample, now);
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
