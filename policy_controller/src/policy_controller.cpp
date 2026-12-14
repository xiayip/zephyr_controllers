// SPDX-License-Identifier: Apache-2.0
#include "policy_controller/policy_controller.hpp"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <pluginlib/class_list_macros.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <urdf/model.h>

namespace policy_controller {
using Callback = controller_interface::CallbackReturn;
using Return = controller_interface::return_type;
using Interfaces = controller_interface::InterfaceConfiguration;

namespace {
int64_t steady_now() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

template <class T>
bool map_interfaces(const std::vector<T>& handles, const Interfaces& desired,
                    std::vector<size_t>& indices) {
  indices.clear();
  for (const auto& name : desired.names) {
    const auto it = std::find_if(handles.begin(), handles.end(),
                                 [&](const auto& handle) { return handle.get_name() == name; });
    if (it == handles.end()) return false;
    indices.push_back(it - handles.begin());
  }
  return true;
}

void set_number(std::string& value, int64_t num) {
  char buffer[32];
  const auto end = std::to_chars(buffer, buffer + sizeof(buffer), num);
  value.assign(buffer, end.ptr);
}
} // namespace

Callback PolicyController::on_init() {
  try {
    auto node = get_node();
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    node->declare_parameter("joints", std::vector<std::string>{}, fixed);
    for (auto key : {"downstream_controller", "gripper_controller", "gripper_joint"})
      node->declare_parameter(key, std::string{}, fixed);
    node->declare_parameter("max_velocity", std::vector<double>{}, fixed);
    node->declare_parameter("max_acceleration", std::vector<double>{}, fixed);
    node->declare_parameter("gripper_velocity", grip_velocity_, fixed);
    node->declare_parameter("gripper_effort", grip_effort_, fixed);
    node->declare_parameter("reference_response_time", config_.reference_response_time, fixed);
    node->declare_parameter("max_tracking_error", config_.max_tracking_error, fixed);
    node->declare_parameter("max_target_step", config_.max_target_step, fixed);
    node->declare_parameter("max_update_period", config_.max_update_period, fixed);
    node->declare_parameter("startup_timeout", config_.startup_timeout, fixed);
    node->declare_parameter("command_timeout", config_.command_timeout, fixed);
    node->declare_parameter("max_observation_age", config_.max_observation_age, fixed);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Policy initialization failed: %s", e.what());
    return Callback::ERROR;
  }
  return Callback::SUCCESS;
}

Callback PolicyController::on_configure(const rclcpp_lifecycle::State&) {
  try {
    auto node = get_node();
    names_ = node->get_parameter("joints").as_string_array();
    downstream_ = node->get_parameter("downstream_controller").as_string();
    gripper_controller_ = node->get_parameter("gripper_controller").as_string();
    measured_.resize(names_.size());
    names_.push_back(node->get_parameter("gripper_joint").as_string());
    if (measured_.empty() || downstream_.empty() || gripper_controller_.empty() ||
        downstream_ == gripper_controller_ ||
        std::find(names_.begin(), names_.end(), "") != names_.end() ||
        std::set<std::string>(names_.begin(), names_.end()).size() != names_.size())
      throw std::invalid_argument(
          "distinct arm joints, gripper joint and downstream controllers required");

    const auto param = [&](const char* name) { return node->get_parameter(name).as_double(); };
    grip_velocity_ = param("gripper_velocity");
    grip_effort_ = param("gripper_effort");
    for (double v : {grip_velocity_, grip_effort_})
      if (!std::isfinite(v) || v < 0 || v > 1)
        throw std::invalid_argument("normalized gripper velocity and effort required");
    config_.max_velocity = node->get_parameter("max_velocity").as_double_array();
    config_.max_acceleration = node->get_parameter("max_acceleration").as_double_array();
    config_.reference_response_time = param("reference_response_time");
    config_.max_tracking_error = param("max_tracking_error");
    config_.max_target_step = param("max_target_step");
    config_.max_update_period = param("max_update_period");
    config_.startup_timeout = param("startup_timeout");
    config_.command_timeout = param("command_timeout");
    config_.max_observation_age = param("max_observation_age");
    config_.lower.clear();
    config_.upper.clear();
    urdf::Model model;
    if (!model.initString(get_robot_description())) throw std::invalid_argument("invalid URDF");
    const auto& hard = get_hard_joint_limits();
    for (size_t i = 0; i < measured_.size(); ++i) {
      auto joint = model.getJoint(names_[i]);
      if (!joint || !joint->limits || joint->type != urdf::Joint::REVOLUTE)
        throw std::invalid_argument("bounded revolute joint required: " + names_[i]);
      double lower = joint->limits->lower;
      double upper = joint->limits->upper;
      double velocity = joint->limits->velocity;
      if (auto it = hard.find(names_[i]); it != hard.end()) {
        if (it->second.has_position_limits) {
          lower = std::max(lower, it->second.min_position);
          upper = std::min(upper, it->second.max_position);
        }
        if (it->second.has_velocity_limits) velocity = std::min(velocity, it->second.max_velocity);
        if (it->second.has_acceleration_limits)
          config_.max_acceleration.at(i) =
              std::min(config_.max_acceleration.at(i), it->second.max_acceleration);
      }
      config_.lower.push_back(lower);
      config_.upper.push_back(upper);
      if (!std::isfinite(velocity) || !std::isfinite(config_.max_velocity.at(i)))
        throw std::invalid_argument("invalid velocity limit");
      config_.max_velocity[i] = std::min(config_.max_velocity[i], velocity);
    }
    executor_.configure(config_);
    subscription_ = node->create_subscription<Trajectory>(
        "~/action_chunk", rclcpp::QoS(1).best_effort().durability_volatile(),
        [this](const Trajectory& msg) { receive(msg); });
    stop_service_ = node->create_service<Stop>(
        "~/stop", [this](const std::shared_ptr<Stop::Request>, std::shared_ptr<Stop::Response> res) {
          const auto session = active_.load();
          if (session) stop_request_.store(session);
          res->success = session != 0;
          res->message = session ? "policy stop requested, last gripper command retained, check status"
                                 : "inactive";
        });

    status_ = std::make_unique<realtime_tools::RealtimePublisher<Diagnostics>>(
        node->create_publisher<Diagnostics>("~/status", rclcpp::QoS(1)));
    auto& diag = status_->msg_.status.emplace_back();
    diag.name = node->get_name();
    diag.hardware_id = "policy_controller";
    diag.message.reserve(128);
    for (auto key : {"state", "reason", "session", "observation_ns", "observation_age_ns"}) {
      auto& kv = diag.values.emplace_back();
      kv.key = key;
      kv.value.reserve(128);
    }
    state_ = std::make_unique<realtime_tools::RealtimePublisher<State>>(
        node->create_publisher<State>("~/controller_state", rclcpp::QoS(1)));
    auto& msg = state_->msg_;
    msg.joint_names = names_;
    for (auto* point : {&msg.reference, &msg.feedback, &msg.error, &msg.output})
      point->positions.resize(names_.size());
    msg.output.velocities.resize(names_.size());
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Policy configuration failed: %s", e.what());
    return Callback::ERROR;
  }
  return Callback::SUCCESS;
}

Interfaces PolicyController::command_interface_configuration() const {
  Interfaces result{controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (size_t i = 0; i < measured_.size(); ++i)
    for (auto field : {"position", "velocity"})
      result.names.push_back(downstream_ + "/" + names_[i] + "/" + field);
  if (!names_.empty())
    for (auto field : {"position", "velocity", "effort"})
      result.names.push_back(gripper_controller_ + "/" + names_.back() + "/" + field);
  return result;
}

Interfaces PolicyController::state_interface_configuration() const {
  Interfaces result{controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (const auto& name : names_) result.names.push_back(name + "/position");
  if (!names_.empty())
    for (auto field : {"velocity", "effort"}) result.names.push_back(names_.back() + "/" + field);
  return result;
}

bool PolicyController::read() {
  auto get = [&](size_t i) {
    return state_interfaces_[states_[i]].get_optional().value_or(
        std::numeric_limits<double>::quiet_NaN());
  };
  const auto n = measured_.size();
  for (size_t i = 0; i < n; ++i) measured_[i] = get(i);
  grip_ = get(n);
  // OmniPicker can retain an old position for TF when other measurements go invalid.
  return std::isfinite(get(n + 1)) && std::isfinite(get(n + 2));
}

bool PolicyController::write() {
  auto set = [&](size_t i, double value) { return command_interfaces_[commands_[i]].set_value(value); };
  const auto n = measured_.size();
  bool ok = true;
  for (size_t i = 0; i < n && ok; ++i)
    ok = set(2 * i, executor_.position()[i]) && set(2 * i + 1, executor_.velocity()[i]);
  if (ok)
    ok = set(2 * n + 1, grip_velocity_) && set(2 * n + 2, grip_effort_) &&
         set(2 * n, executor_.gripper());
  if (!ok) {
    // Writes across loaned handles are not atomic. Request zero arm velocity
    // on every available axis before reporting the failed update to the manager.
    for (size_t i = 0; i < n; ++i) (void)set(2 * i + 1, 0.);
  }
  return ok;
}

Callback PolicyController::on_activate(const rclcpp_lifecycle::State&) {
  active_.store(0);
  if (!map_interfaces(command_interfaces_, command_interface_configuration(), commands_) ||
      !map_interfaces(state_interfaces_, state_interface_configuration(), states_) || !read())
    return Callback::ERROR;
  const auto now = get_node()->now().nanoseconds();
  if (!executor_.activate(now, steady_now(), measured_, grip_) || !write()) return Callback::ERROR;
  elapsed_ = 1.;
  activated_ros_.store(now);
  active_.store(++generation_);
  return Callback::SUCCESS;
}

Callback PolicyController::on_deactivate(const rclcpp_lifecycle::State&) {
  if (!active_.exchange(0)) return Callback::SUCCESS;
  executor_.stop();
  return write() ? Callback::SUCCESS : Callback::ERROR;
}

void PolicyController::receive(const Trajectory& msg) {
  const auto session = active_.load();
  if (!session) return;
  if (callback_session_ != session) {
    callback_session_ = session;
    rejected_ = false;
    newest_stamp_ = activated_ros_.load();
  }
  if (rejected_) return; // Preserve the first failure even across closely spaced callbacks.

  Packet packet;
  packet.session = session;
  auto& c = packet.chunk;
  c.received_ns = steady_now();
  const auto now = get_node()->now().nanoseconds();
  const auto reject = [&](const char* reason) {
    packet.rejection = reason;
    rejected_ = true;
    packets_.writeFromNonRT(packet);
  };
  const auto& stamp = msg.header.stamp;
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000u || (!stamp.sec && !stamp.nanosec))
    return reject("invalid observation timestamp");
  c.stamp_ns = int64_t(stamp.sec) * 1000000000 + stamp.nanosec;
  if (c.stamp_ns <= newest_stamp_) return;
  if (c.stamp_ns > now) return reject("future observation");
  if (now - c.stamp_ns > config_.max_observation_age * 1e9) return reject("observation expired");
  if (msg.joint_names != names_) return reject("joint names or order mismatch");
  if (msg.points.size() < 2 || msg.points.size() > Executor::max_points)
    return reject("invalid point count");
  c.points.reserve(msg.points.size());
  for (const auto& point : msg.points) {
    const auto& t = point.time_from_start;
    if (t.sec < 0 || t.nanosec >= 1000000000u) return reject("invalid sample duration");
    if (point.positions.size() != names_.size() || !point.velocities.empty() ||
        !point.accelerations.empty() || !point.effort.empty())
      return reject("expected arm and gripper positions only");
    c.points.push_back({int64_t(t.sec) * 1000000000 + t.nanosec, point.positions});
  }
  if (const auto* error = executor_.validate(c)) return reject(error);
  if (now - c.stamp_ns > c.points.back().offset_ns) return reject("action window exhausted");
  newest_stamp_ = c.stamp_ns;
  packets_.writeFromNonRT(packet);
}

Return PolicyController::update(const rclcpp::Time& time, const rclcpp::Duration& period) {
  if (!active_.load()) return Return::OK;
  const auto* packet = packets_.readFromRT();
  const bool current = packet && packet->session == generation_;
  if (!read()) executor_.fault("invalid gripper feedback");
  if (current && packet->rejection) executor_.fault(packet->rejection);
  if (stop_request_.load() == generation_) executor_.stop();
  auto now = time.nanoseconds();
  // The callback can run after the manager timestamp and before this update.
  // It already rejected future stamps on receipt. Sample the same ROS clock again.
  if (current && packet->chunk.stamp_ns > now) now = get_node()->now().nanoseconds();
  executor_.update(now, steady_now(), period.seconds(), measured_, grip_,
                   current ? &packet->chunk : nullptr);
  if (!write()) {
    executor_.fault("command interface write failed");
    return Return::ERROR;
  }
  publish(time, period.seconds());
  return Return::OK;
}

void PolicyController::publish(const rclcpp::Time& time, double dt) {
  if (state_->trylock()) {
    auto& msg = state_->msg_;
    msg.header.stamp = time;
    for (size_t i = 0; i < measured_.size(); ++i) {
      msg.reference.positions[i] = executor_.target()[i];
      msg.output.positions[i] = executor_.position()[i];
      msg.output.velocities[i] = executor_.velocity()[i];
      msg.feedback.positions[i] = measured_[i];
      msg.error.positions[i] = msg.reference.positions[i] - measured_[i];
    }
    msg.reference.positions.back() = msg.output.positions.back() = executor_.gripper();
    msg.output.velocities.back() = grip_velocity_;
    msg.feedback.positions.back() = grip_;
    msg.error.positions.back() = executor_.gripper() - grip_;
    state_->unlockAndPublish();
  }
  elapsed_ += (dt > 0. ? dt : .05);
  if (elapsed_ >= .05 && status_->trylock()) {
    auto& msg = status_->msg_;
    msg.header.stamp = time;
    auto& d = msg.status.front();
    d.level = executor_.faulted() ? d.ERROR : d.OK;
    d.message = executor_.reason();
    d.values[0].value = executor_.state();
    d.values[1].value = executor_.reason();
    set_number(d.values[2].value, generation_);
    const int64_t stamp = executor_.observation_ns();
    set_number(d.values[3].value, stamp);
    set_number(d.values[4].value, stamp ? time.nanoseconds() - stamp : -1);
    status_->unlockAndPublish();
    elapsed_ = 0.;
  }
}
} // namespace policy_controller

PLUGINLIB_EXPORT_CLASS(policy_controller::PolicyController, controller_interface::ControllerInterface)
