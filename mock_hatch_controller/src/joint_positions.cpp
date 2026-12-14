#include "mock_hatch_controller/mock_hatch_controller.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include "urdf/model.h"

namespace mock_hatch_controller {

void MockHatchController::configure_joints() {
  names_ = get_node()->get_parameter("joints").as_string_array();
  const auto closed = get_node()->get_parameter("closed_positions").as_double_array();
  const std::set<std::string> unique(names_.begin(), names_.end());
  if (names_.size() != 2 || unique.size() != 2 || unique.count("") ||
      (!closed.empty() && closed.size() != 2)) {
    throw std::invalid_argument("Two unique joints required: [hatch, cover], with matching closed positions");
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
}

controller_interface::InterfaceConfiguration
MockHatchController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & name : names_) { config.names.push_back(name + "/position"); }
  return config;
}

controller_interface::InterfaceConfiguration
MockHatchController::state_interface_configuration() const {
  return command_interface_configuration();
}

bool MockHatchController::assign_joints() {
  for (std::size_t i = 0; i < names_.size(); ++i) {
    const auto expected = names_[i] + "/position";
    const auto c = std::find_if(command_interfaces_.begin(), command_interfaces_.end(),
                               [&](const auto & handle) { return handle.get_name() == expected; });
    const auto s = std::find_if(state_interfaces_.begin(), state_interfaces_.end(),
                               [&](const auto & handle) { return handle.get_name() == expected; });
    if (c == command_interfaces_.end() || s == state_interfaces_.end()) { return false; }
    joints_[i].command_index = std::distance(command_interfaces_.begin(), c);
    joints_[i].state_index = std::distance(state_interfaces_.begin(), s);
  }
  return true;
}

bool MockHatchController::read_positions() {
  for (auto & joint : joints_) {
    const auto q = state_interfaces_[joint.state_index].get_optional();
    if (!q || !std::isfinite(*q)) { return false; }
    if (*q < joint.lower-1e-9 || *q > joint.upper+1e-9) {
      // IsaacReadJointState reports 4 decimal places, e.g. -pi/2 as -1.5708.
      // Accept only that exact rounded endpoint, never a wider position range.
      const double limit = *q < joint.lower ? joint.lower : joint.upper;
      if (!isaac_ || std::abs(*q - std::round(limit * 1e4) / 1e4) > 1e-9) { return false; }
    }
    joint.measured = std::clamp(*q, joint.lower, joint.upper);
  }
  return true;
}

bool MockHatchController::write_positions(const double * targets, double dt) {
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    auto & joint = joints_[i];
    if (!targets) {
      // On cancellation or timeout, latch the measured pose once in Isaac.
      // Lifecycle calls (dt == 0) always replace the reference.
      if (!isaac_ || !holding_ || dt == 0.0) { joint.reference = joint.measured; }
    } else if (std::isfinite(dt) && dt > 0) {
      const double target = joint.closed + targets[i]*(joint.open-joint.closed);
      const double step = joint.velocity*std::min(dt, 0.1);
      const double delta = target-joint.reference;
      joint.reference = std::abs(delta) <= step ? target : joint.reference + std::copysign(step, delta);
    }
    if (!command_interfaces_[joint.command_index].set_value(joint.reference)) { return false; }
  }
  holding_ = !targets;
  return true;
}

void MockHatchController::publish_state() {
  if (state_publisher_->trylock()) {
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      const auto & joint = joints_[i];
      state_publisher_->msg_.data[i] = (joint.measured-joint.closed)/(joint.open-joint.closed);
    }
    state_publisher_->unlockAndPublish();
  }
}
}  // namespace mock_hatch_controller
