#pragma once

#include <atomic>
#include <chrono>
#include <memory>
#include <limits>
#include <string>
#include <vector>
#include <controller_interface/controller_interface.hpp>
#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <moveit_msgs/msg/servo_status.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include "teleop_joint_controller/reference_filter.hpp"

namespace teleop_joint_controller {
class TeleopJointController : public controller_interface::ControllerInterface {
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State&) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State&) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update(const rclcpp::Time&, const rclcpp::Duration&) override;
private:
  struct Waypoint {
    std::vector<double> positions;
    int64_t stamp_ns{0};
  };
  struct Command {
    std::vector<Waypoint> points;
    int64_t received_ns{0};
    int64_t source_ns{0};
    uint64_t session{0};
  };
  struct ServoHoldState {
    uint64_t session{0};
    int64_t last_hold_ns{0};
    bool active{false};
    int code{0};
  };
  struct RejectedCommand {
    uint64_t session{0};
    const char* reason{nullptr};
    int point{-1}, joint{-1};
    double observed{NAN}, reference{NAN}, limit{NAN};
    int64_t receive_ros_ns{0}, check_ros_ns{0}, source_ros_ns{0}, callback_duration_ns{0};
    int64_t rmw_source_ns{0}, rmw_received_ns{0};
  };
  static int64_t steady_now();
  void receive(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg, const rclcpp::MessageInfo& info);
  void receive_servo_status(const moveit_msgs::msg::ServoStatus::SharedPtr msg);
  void fault(const char* reason, int joint = -1,
             double observed = std::numeric_limits<double>::quiet_NaN(),
             double reference = std::numeric_limits<double>::quiet_NaN(),
             double limit = std::numeric_limits<double>::quiet_NaN());
  bool write();
  void publish(const rclcpp::Time&, double dt);
  bool read_positions();
  std::vector<std::string> joints_;
  std::string downstream_;
  std::vector<size_t> pos_commands_, vel_commands_, pos_states_;
  std::vector<double> lower_, upper_, actual_, target_, previous_target_, sampled_target_;
  ReferenceFilter filter_;
  double command_timeout_{0.1}, startup_timeout_{1.0}, max_period_{0.05};
  double max_target_step_{0.15}, max_tracking_error_{0.15};
  bool seen_command_{false}, faulted_{false}, servo_hold_{false}, timeout_hold_{false};
  bool fault_is_rejection_{false};
  RejectedCommand fault_rejection_;
  const char* reason_{"inactive"};
  int fault_joint_{-1};
  double fault_observed_{NAN}, fault_reference_{NAN}, fault_limit_{NAN};
  double fault_actual_{NAN}, fault_output_{NAN};
  int64_t activated_ns_{0}, last_received_ns_{0}, last_source_ns_{0};
  uint64_t current_session_{0};
  // Accessed only by the mutually exclusive subscription callback. Reject
  // reordered packets before they can replace the window used by update().
  uint64_t callback_session_{0};
  int64_t callback_source_ns_{0};
  std::atomic<uint64_t> active_session_{0}, invalid_session_{0};
  std::atomic<uint64_t> servo_stop_session_{0};
  std::atomic<int> servo_stop_code_{0};
  // Callback-owned state is copied coherently to the update thread. Retain the
  // last bound time even when a normal status arrives before the next update.
  ServoHoldState callback_servo_hold_;
  realtime_tools::RealtimeBuffer<ServoHoldState> servo_hold_state_;
  realtime_tools::RealtimeBuffer<Command> commands_;
  realtime_tools::RealtimeBuffer<RejectedCommand> rejected_commands_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr subscription_;
  rclcpp::Subscription<moveit_msgs::msg::ServoStatus>::SharedPtr servo_status_subscription_;
  using State = control_msgs::msg::JointTrajectoryControllerState;
  using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
  std::shared_ptr<realtime_tools::RealtimePublisher<State>> state_pub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<Diagnostics>> status_pub_;
  double status_elapsed_{0.0};
};
} // namespace teleop_joint_controller
