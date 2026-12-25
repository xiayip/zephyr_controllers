// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cmath>
#include <atomic>
#include <map>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace zephyr::mpc {
inline bool runtimeControllerParameter(const std::string& name) {
  return name == "solver_config_file" || name == "collision_check.enabled" ||
      name == "future_time_offset" || name == "reference_input.mode" ||
      name == "output_policy.max_velocity" || name == "output_policy.max_acceleration" ||
      name == "output_policy.max_tracking_error" || name == "output_policy.reference_response_time" ||
      name == "output_policy.position_limit_tolerance";
}

// Source-independent capabilities. Device/session protocols belong to the source
// adapter; these settings only select controller input ownership and output policy.
class ControllerConfiguration {
public:
  enum class Input { Standard, PoseStream };
  enum class Output { Direct, BoundedPosition };

  static Input parseInput(const std::string& mode) {
    if (mode == "standard") return Input::Standard;
    if (mode == "pose_stream") return Input::PoseStream;
    throw std::invalid_argument("reference_input.mode must be standard or pose_stream");
  }

  explicit ControllerConfiguration(const rclcpp_lifecycle::LifecycleNode::SharedPtr& node, bool managed_updates = false) {
    // A stale deployment must fail explicitly, never silently reopen public inputs.
    for (const auto& item : node->get_node_parameters_interface()->get_parameter_overrides())
      rejectDeprecated(item.first);
    for (const auto& name : node->list_parameters({}, 0).names) rejectDeprecated(name);
    const auto parameter = [&](const std::string& name, const auto& fallback) {
      using T = std::decay_t<decltype(fallback)>;
      const auto value = node->has_parameter(name) ? node->get_parameter(name).get_value<T>() :
          node->declare_parameter<T>(name, fallback);
      parameters_.emplace(name, rclcpp::Parameter(name, value).get_parameter_value());
      return value;
    };
    input = parseInput(parameter("reference_input.mode", std::string("standard")));
    const auto output_name = parameter("output_policy.mode", std::string("direct"));
    if (output_name == "direct") output = Output::Direct;
    else if (output_name == "bounded_position") output = Output::BoundedPosition;
    else throw std::invalid_argument("output_policy.mode must be direct or bounded_position");
    allow_profile_updates = parameter("motion_profile.allow_updates", true);
    stream_topic = parameter("stream.target_topic", std::string("~/pose_target"));
    stream_service = parameter("stream.enable_service", std::string("~/enable_stream"));
    command_timeout = parameter("stream.command_timeout", 0.1);
    max_message_age = parameter("stream.max_message_age", 0.1);
    start_translation = parameter("stream.start_translation", 0.01);
    start_rotation = parameter("stream.start_rotation", 0.05);
    max_velocity = parameter("output_policy.max_velocity", std::vector<double>{});
    max_acceleration = parameter("output_policy.max_acceleration", std::vector<double>{});
    max_tracking_error = parameter("output_policy.max_tracking_error", 0.15);
    reference_response_time = parameter("output_policy.reference_response_time", 0.01);
    position_limit_tolerance = parameter("output_policy.position_limit_tolerance", 0.0);
    if (stream_topic.empty() || stream_service.empty())
      throw std::invalid_argument("stream topic and enable service must be nonempty");
    // Bound seconds-to-nanoseconds conversion and reject a zero-duration watchdog.
    if (!std::isfinite(command_timeout) || command_timeout < 1e-9 || command_timeout > 3600.0)
      throw std::invalid_argument("stream.command_timeout must be in [1e-9, 3600] seconds");
    for (double value : {max_message_age, start_translation, start_rotation, max_tracking_error})
      if (!std::isfinite(value) || value <= 0)
        throw std::invalid_argument("stream and output tolerances must be finite and positive");
    if (!std::isfinite(reference_response_time) || reference_response_time < 0)
      throw std::invalid_argument("output_policy.reference_response_time must be finite and nonnegative");
    if (!std::isfinite(position_limit_tolerance) || position_limit_tolerance < 0)
      throw std::invalid_argument("output_policy.position_limit_tolerance must be finite and nonnegative");
    if (boundedPosition()) {
      if (max_velocity.empty() || max_velocity.size() != max_acceleration.size())
        throw std::invalid_argument("bounded_position requires matching nonempty velocity/acceleration arrays");
      for (const auto& limits : {max_velocity, max_acceleration})
        for (double limit : limits)
          if (!std::isfinite(limit) || limit <= 0)
            throw std::invalid_argument("output_policy joint limits must be finite and positive");
    }
    // Includes predeclared parameter overrides, whose descriptor may be writable.
    callback_ = node->add_on_set_parameters_callback(
        [values = parameters_, managed_updates](const std::vector<rclcpp::Parameter>& changes) {
          rcl_interfaces::msg::SetParametersResult result; result.successful = true;
          for (const auto& change : changes) {
            const auto& name = change.get_name();
            const auto found = values.find(name);
            const bool owned = name.rfind("reference_input.", 0) == 0 || name.rfind("stream.", 0) == 0 ||
                name.rfind("output_policy.", 0) == 0 || name.rfind("motion_profile.", 0) == 0 ||
                name.rfind("teleop.", 0) == 0;
            if (managed_updates && runtimeControllerParameter(name)) continue;
            if (owned && (found == values.end() || change.get_parameter_value() != found->second)) {
              result.successful = false;
              result.reason = name + " is initialization-only; reload the controller";
            }
          }
          return result;
        });
  }
  bool streaming() const { return input == Input::PoseStream; }
  bool boundedPosition() const { return output == Output::BoundedPosition; }
  void validateModel(bool mobile, bool gripper, size_t model_size, size_t arm_size) const {
    if (boundedPosition() && (mobile || gripper || model_size != arm_size || max_velocity.size() != arm_size))
      throw std::invalid_argument("bounded_position requires a fixed-base arm-only model and one limit per joint");
  }
  std::atomic<Input> input{Input::Standard};
  Output output{Output::Direct};
  bool allow_profile_updates{true};
  std::string stream_topic, stream_service;
  double command_timeout, max_message_age, start_translation, start_rotation;
  std::vector<double> max_velocity, max_acceleration;
  double max_tracking_error, reference_response_time;
  // Action admission reads the active allowance across controller reactivations.
  std::atomic<double> position_limit_tolerance{0.};
private:
  static void rejectDeprecated(const std::string& name) {
    if (name.rfind("teleop.", 0) == 0)
      throw std::invalid_argument("Removed " + name + "; configure reference_input, stream, output_policy and motion_profile instead");
  }
  std::map<std::string, rclcpp::ParameterValue> parameters_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr callback_;
};
}  // namespace zephyr::mpc
