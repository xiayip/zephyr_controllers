#include "normalized_position_controller/normalized_position_controller.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include "pluginlib/class_list_macros.hpp"
#include "urdf/model.h"

namespace normalized_position_controller {
using CB = controller_interface::CallbackReturn;
using RT = controller_interface::return_type;

CB NormalizedPositionController::on_init() {
  auto_declare<std::vector<std::string>>("joints", {});
  auto_declare<std::vector<double>>("closed_positions", {});
  return CB::SUCCESS;
}

CB NormalizedPositionController::on_configure(const rclcpp_lifecycle::State &) {
  active_.store(false);
  input_.initRT(nullptr);
  try {
    names_ = get_node()->get_parameter("joints").as_string_array();
    const auto closed = get_node()->get_parameter("closed_positions").as_double_array();
    const std::set<std::string> unique(names_.begin(), names_.end());
    if (names_.empty() || unique.size() != names_.size() || unique.count("") ||
        (!closed.empty() && closed.size() != names_.size())) {
      throw std::invalid_argument("Joint lists must contain unique nonempty names");
    }
    urdf::Model model;
    if (!model.initString(get_robot_description())) { throw std::invalid_argument("Invalid URDF"); }
    joints_.clear();
    for (const auto & name : names_) {
      const auto joint = model.getJoint(name);
      if (!joint || joint->mimic || !joint->limits ||
          (joint->type != urdf::Joint::REVOLUTE && joint->type != urdf::Joint::PRISMATIC)) {
        throw std::invalid_argument("Independent bounded revolute/prismatic joint required: " + name);
      }
      const auto & l = *joint->limits;
      if (!std::isfinite(l.lower) || !std::isfinite(l.upper) || l.lower >= l.upper ||
          !std::isfinite(l.upper-l.lower) || !std::isfinite(l.velocity) || l.velocity <= 0) {
        throw std::invalid_argument("Invalid position/velocity limits: " + name);
      }
      const double endpoint = closed.empty() ? l.lower : closed[joints_.size()];
      if (endpoint != l.lower && endpoint != l.upper) {
        throw std::invalid_argument("Closed position must match a URDF endpoint: " + name);
      }
      const bool reverse = endpoint == l.upper;
      joints_.push_back({l.lower, l.upper, reverse ? l.upper : l.lower,
                         reverse ? l.lower : l.upper, l.velocity});
    }
    subscriber_ = get_node()->create_subscription<Message>("~/commands", rclcpp::QoS(1),
      [this](Message::SharedPtr message) {
        if (active_.load()) { input_.writeFromNonRT(message); }
      });
    state_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<Message>>(
        get_node()->create_publisher<Message>("~/state", rclcpp::QoS(1)));
    state_publisher_->msg_.data.resize(names_.size());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Normalized position configuration: %s", e.what());
    return CB::ERROR;
  }
  return CB::SUCCESS;
}

controller_interface::InterfaceConfiguration
NormalizedPositionController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & name : names_) { config.names.push_back(name + "/position"); }
  return config;
}

controller_interface::InterfaceConfiguration
NormalizedPositionController::state_interface_configuration() const {
  return command_interface_configuration();
}

bool NormalizedPositionController::read_positions() {
  for (auto & joint : joints_) {
    const auto q = state_interfaces_[joint.state_index].get_optional();
    if (!q || !std::isfinite(*q) || *q < joint.lower-1e-9 || *q > joint.upper+1e-9) { return false; }
    joint.measured = std::clamp(*q, joint.lower, joint.upper);
  }
  return true;
}

CB NormalizedPositionController::on_activate(const rclcpp_lifecycle::State &) {
  active_.store(false);
  input_.initRT(nullptr);
  for (std::size_t i = 0; i < names_.size(); ++i) {
    const auto expected = names_[i] + "/position";
    const auto c = std::find_if(command_interfaces_.begin(), command_interfaces_.end(),
                               [&](const auto & handle) { return handle.get_name() == expected; });
    const auto s = std::find_if(state_interfaces_.begin(), state_interfaces_.end(),
                               [&](const auto & handle) { return handle.get_name() == expected; });
    if (c == command_interfaces_.end() || s == state_interfaces_.end()) { return CB::ERROR; }
    joints_[i].command_index = std::distance(command_interfaces_.begin(), c);
    joints_[i].state_index = std::distance(state_interfaces_.begin(), s);
  }
  if (!read_positions()) { return CB::ERROR; }
  for (auto & joint : joints_) {
    joint.reference = joint.measured;
    if (!command_interfaces_[joint.command_index].set_value(joint.reference)) { return CB::ERROR; }
  }
  active_.store(true);
  return CB::SUCCESS;
}

CB NormalizedPositionController::on_deactivate(const rclcpp_lifecycle::State &) {
  active_.store(false);
  input_.initRT(nullptr);
  if (read_positions()) {
    for (auto & joint : joints_) {
      joint.reference = joint.measured;
      if (!command_interfaces_[joint.command_index].set_value(joint.reference)) { return CB::ERROR; }
    }
  }
  return CB::SUCCESS;
}

RT NormalizedPositionController::update(const rclcpp::Time &, const rclcpp::Duration & period) {
  if (!active_.load()) { return RT::OK; }
  if (!read_positions()) { return RT::ERROR; }
  const auto & message = *input_.readFromRT();
  const bool valid = message && message->data.size() == joints_.size() &&
      std::all_of(message->data.begin(), message->data.end(), [](double v) {
        return std::isfinite(v) && v >= 0.0 && v <= 1.0;
      });
  const double dt = period.seconds();
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    auto & joint = joints_[i];
    if (!valid) {
      joint.reference = joint.measured;  // Invalid input also cancels the old target.
    } else if (std::isfinite(dt) && dt > 0) {
      const double target = joint.closed + message->data[i]*(joint.open-joint.closed);
      const double step = joint.velocity*std::min(dt, 0.1);
      const double delta = target-joint.reference;
      joint.reference = std::abs(delta) <= step ? target : joint.reference + std::copysign(step, delta);
    }
    if (!command_interfaces_[joint.command_index].set_value(joint.reference)) { return RT::ERROR; }
  }
  if (state_publisher_->trylock()) {
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      const auto & joint = joints_[i];
      state_publisher_->msg_.data[i] = (joint.measured-joint.closed)/(joint.open-joint.closed);
    }
    state_publisher_->unlockAndPublish();
  }
  return RT::OK;
}
}  // namespace normalized_position_controller
PLUGINLIB_EXPORT_CLASS(normalized_position_controller::NormalizedPositionController,
                       controller_interface::ControllerInterface)
