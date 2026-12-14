// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include "policy_controller/executor.hpp"

namespace policy_controller {
class PolicyController : public controller_interface::ControllerInterface {
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State&) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State&) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update(const rclcpp::Time&, const rclcpp::Duration&) override;

private:
  using Trajectory = trajectory_msgs::msg::JointTrajectory;
  using Stop = std_srvs::srv::Trigger;
  using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
  using State = control_msgs::msg::JointTrajectoryControllerState;

  struct Packet {
    uint64_t session{0};
    const char* rejection{nullptr};
    Chunk chunk;
  };

  void receive(const Trajectory& msg);
  bool read();
  bool write();
  void publish(const rclcpp::Time& time, double dt);

  Config config_;
  Executor executor_;
  std::vector<std::string> names_; // Last entry is always the gripper.
  std::string downstream_, gripper_controller_;
  std::vector<size_t> commands_, states_;
  std::vector<double> measured_;
  double grip_{0.}, grip_velocity_{.5}, grip_effort_{1.};
  uint64_t generation_{0};
  std::atomic<uint64_t> active_{0}, stop_request_{0};
  std::atomic<int64_t> activated_ros_{0};
  // Only touched by the mutually exclusive input callback.
  uint64_t callback_session_{0};
  int64_t newest_stamp_{0};
  bool rejected_{false};
  realtime_tools::RealtimeBuffer<Packet> packets_;
  rclcpp::Subscription<Trajectory>::SharedPtr subscription_;
  rclcpp::Service<Stop>::SharedPtr stop_service_;
  std::unique_ptr<realtime_tools::RealtimePublisher<Diagnostics>> status_;
  std::unique_ptr<realtime_tools::RealtimePublisher<State>> state_;
  double elapsed_{0.};
};
} // namespace policy_controller
