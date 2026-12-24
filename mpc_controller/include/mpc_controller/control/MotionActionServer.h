// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <zephyr_msgs/action/execute_cartesian_motion.hpp>
#include <mpc_controller/control/MotionRuntime.h>
#include <mpc_controller/control/TimedMotion.h>
#include <mpc_controller/control/TcpReferenceManager.h>
#include <thread>

namespace zephyr::mpc {
// Motion I/O stays mutually exclusive on its own executor, independent of the
// controller-manager executor's other callbacks. RT/lifecycle use MotionRuntime.
class MotionActionServer {
public:
  using Action = zephyr_msgs::action::ExecuteCartesianMotion;
  using Handle = rclcpp_action::ServerGoalHandle<Action>;
  MotionActionServer(rclcpp_lifecycle::LifecycleNode::SharedPtr node,
                    std::shared_ptr<TcpReferenceManager> reference,
                    std::shared_ptr<MotionRuntime> runtime);
  ~MotionActionServer();
  // The profile coordinator shares ownership admission with motion/stream I/O.
  rclcpp::CallbackGroup::SharedPtr callbackGroup() const { return io_group_; }
  // A confirmed finite timeout handoff must not restart the solver in the
  // interval between the service reply and controller-manager deactivation.
  bool holdingForHandoff(uint64_t epoch) const noexcept {
    return epoch != 0 && handoff_epoch_.load(std::memory_order_acquire) == epoch;
  }
  TimedMotion timedMotion() const;
  void shutdown();
private:
  rclcpp_action::GoalResponse goal(const rclcpp_action::GoalUUID&,
                                 std::shared_ptr<const Action::Goal>);
  void accepted(std::shared_ptr<Handle>);
  void tick();
  void streamTarget(const geometry_msgs::msg::PoseStamped&);
  void streamEnable(bool enable, std_srvs::srv::SetBool::Response&);
  std::string streamDiagnostics(int64_t now) const;
  void stop(uint16_t reason, const std::string& message);
  void updateStop(const MotionSample&, int64_t now);
  void releaseStop();
  std::string stopDetail(const MotionSample&, int64_t now) const;
  void finish(bool success, const MotionSample& sample);
  geometry_msgs::msg::PoseStamped actual(const MotionSample&) const;
  bool fresh(const MotionSample&) const;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<TcpReferenceManager> reference_;
  std::shared_ptr<MotionRuntime> runtime_;
  rclcpp::CallbackGroup::SharedPtr io_group_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> io_executor_;
  std::atomic_bool io_stopping_{false};
  std::thread io_thread_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reconfigure_check_service_;
  rclcpp::Publisher<MotionStatus>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr stream_sub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr stream_service_;
  geometry_msgs::msg::PoseStamped stream_target_;
  int64_t stream_target_received_{0}, stream_target_stamp_{0};
  uint64_t stream_epoch_{0};
  int64_t stream_callback_ns_{0};
  uint64_t stream_callbacks_{0}, stream_commits_{0};
  double stream_message_age_{0};
  const char* stream_decision_{"no message"};
  bool stream_disable_pending_{false};
  bool deadline_hold_{false};
  int64_t last_hold_ack_ns_{0};
  uint64_t last_timeout_epoch_{0};
  int64_t timeout_result_ns_{0};
  std::atomic<uint64_t> handoff_epoch_{0};
  int64_t quiet_ns_{0}, last_stop_error_ns_{0};
  std::string last_arrival_failure_;
  int64_t last_arrival_failure_ns_{0};
  double stream_max_age_{0.1}, stream_start_translation_{0.01}, stream_start_rotation_{0.05};
  MotionSample::SpeedLimits arrival_limits_{};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr settling_parameters_callback_;
  struct Commit {
    std::shared_ptr<const Action::Goal> goal;
    std::string id;
    double start;
    uint64_t epoch;
  };
  std::shared_ptr<const Commit> timed_;
  std::shared_ptr<Handle> handle_;
  geometry_msgs::msg::PoseStamped target_;
  bool reserved_{false}, stopping_{false};
  double end_time_{0}, timeout_seconds_{0}, position_error_{0}, orientation_error_{0};
  std::array<double, 2> base_errors_{};
  int64_t started_ns_{0}, settled_ns_{0}, stopped_ns_{0};
  uint64_t stop_token_{0}, activation_epoch_{0};
  uint16_t reason_{MotionStatus::NONE};
  uint16_t reported_fault_reason_{MotionStatus::NONE};
  bool reported_fault_{false};
  std::string message_;
};
}  // namespace zephyr::mpc
