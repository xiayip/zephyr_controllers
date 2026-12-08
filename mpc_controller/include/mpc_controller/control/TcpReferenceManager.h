// SPDX-License-Identifier: Apache-2.0
// Zephyr adaptation of fiveages-sim/arms_ros2_control; see UPSTREAM.md.
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <mpc_controller/control/ControlSafety.h>
#include <mpc_controller/control/ControllerConfiguration.h>
#include <mpc_controller/control/WholeBodyReference.h>
#include <mpc_controller/control/Gripper.h>
#include <nav_msgs/msg/path.hpp>
#include <ocs2_core/Types.h>
#include <ocs2_mpc/SystemObservation.h>
#include <ocs2_oc/synchronized_module/ReferenceManagerDecorator.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <zephyr_msgs/action/execute_cartesian_motion.hpp>

namespace zephyr::mpc {
class RuntimeMotionProfile;
/** One real TCP, with no arm selector or ROS name translation. */
class TcpReferenceManager final : public ocs2::ReferenceManagerDecorator {
public:
  TcpReferenceManager(std::shared_ptr<ocs2::ReferenceManagerInterface> wrapped,
                      std::string base_frame, std::string tcp_frame,
                      size_t input_dim);
  void subscribe(const rclcpp_lifecycle::LifecycleNode::SharedPtr &node, bool managed_updates = false);
  const ControllerConfiguration& configuration() const { return *configuration_; }
  ControllerConfiguration& mutableConfiguration() { return *configuration_; }
  /** Set once during controller initialization, before solver threads start. */
  void setRuntimeProfile(std::shared_ptr<RuntimeMotionProfile> profile);
  void configureWholeBody(bool mobile, std::vector<std::string> joints,
                          ocs2::vector_t lower, ocs2::vector_t upper);
  void configureGripper(GripperConfig config);
  bool gripperAtTarget(const ocs2::vector_t& state, double speed) const;
  const std::shared_ptr<WholeBodyReference>& wholeBodyReference() const { return whole_body_; }
  bool validateTimedGoal(const zephyr_msgs::action::ExecuteCartesianMotion::Goal& goal,
                         std::string& error) const;
  bool validateWholeBodyGoal(const zephyr_msgs::action::ExecuteCartesianMotion::Goal& goal,
                            std::string& error) const;
  // Executor-only final base errors, disabled coordinates report zero.
  std::array<double, 2> wholeBodyErrors(const ocs2::vector_t& state) const;
  void preSolverRun(ocs2::scalar_t init_time, ocs2::scalar_t final_time,
                    const ocs2::vector_t& initial_state) override;
  void setAcceptingTargets(bool accept);
  bool acceptStreamingPose(const geometry_msgs::msg::PoseStamped& pose);
  void setCurrentObservation(const ocs2::SystemObservation &observation);
  /** Nonblocking request; caller retries while the mailbox is busy. */
  bool requestReset(const ocs2::vector_t &pose, double time, double gripper_position = 0.0);
  bool resetReady() const;
  const std::string& referenceFrame() const { return base_frame_; }
  bool claimMotion();
  bool motionSessionValid() const;
  void releaseMotion();
  /** Non-RT profile handoff: reserve all target inputs and replace the reference
   * with measured hold. Finite motion ownership must already be released. */
  bool beginProfileChange(const ocs2::vector_t& measured_pose);
  void endProfileChange();
  bool startMotion(const zephyr_msgs::action::ExecuteCartesianMotion::Goal& goal,
                   const ocs2::vector_t& measured_pose,
                   geometry_msgs::msg::PoseStamped& target, double& end_time,
                   std::string& error, const ocs2::vector_t& measured_state = ocs2::vector_t());
  bool consumeFailure() {
    return failed_.exchange(false, std::memory_order_acq_rel);
  }

private:
  std::unique_ptr<ControllerConfiguration> configuration_;
  void
  updateReference(); // Executor timer only, never controller_manager::update.
  struct ResetRequest {
    std::array<double, 7> pose{};
    double time{0};
    double gripper_position{0};
    uint64_t sequence{0};
  };
  TryWriteMailbox<ResetRequest> reset_mailbox_;
  uint64_t requested_reset_{0}; // RT writer only
  std::atomic<uint64_t> applied_reset_{0};
  std::atomic<double> observation_time_{0};
  std::atomic_bool failed_{false};
  rclcpp::TimerBase::SharedPtr reference_timer_;
  bool transform(const geometry_msgs::msg::PoseStamped &pose,
                 ocs2::vector_t &result) const;
  bool transformPath(const nav_msgs::msg::Path &path,
                     ocs2::vector_array_t &goals) const;
  bool acceptPose(const geometry_msgs::msg::PoseStamped &pose,
                  bool interpolate, bool streaming_source = false);
  void acceptRelative(const geometry_msgs::msg::TwistStamped &delta);
  void acceptPath(const nav_msgs::msg::Path &path, bool continuous = false);
  void plan(const std::vector<ocs2::vector_t> &poses, double duration,
            const ocs2::vector_t* start = nullptr, double speed_scale = 1.0,
            bool continuous = false, const ocs2::vector_array_t& body_states = {},
            const ocs2::vector_t& body_weights = ocs2::vector_t());
  void commit(ocs2::TargetTrajectories target,
              std::shared_ptr<const WholeBodyTrajectory> body = nullptr);
  void prepareWholeBody(const zephyr_msgs::action::ExecuteCartesianMotion::Goal& goal,
                       const ocs2::vector_t& measured_state, ocs2::vector_array_t& states,
                       ocs2::vector_t& weights) const;
  ocs2::vector_t sample(double time) const;
  void publish() const;
  void commitImmediate();
  mutable std::mutex mutex_;
  std::mutex commit_mutex_; // Short non-RT commit only; never taken by control update.
  std::shared_ptr<WholeBodyReference> whole_body_{std::make_shared<WholeBodyReference>()};
  std::shared_ptr<const WholeBodyTrajectory> pending_body_;
  bool mobile_{false};
  GripperConfig gripper_;
  int gripper_index_{-1};
  double gripper_target_{0}; // Executor-owned, reset seeds from measured position.
  std::vector<std::string> joints_;
  ocs2::vector_t lower_, upper_, body_velocity_limits_;
  TargetSession target_session_;
  bool motion_owned_{false};  // Protected by mutex_, including topic commits.
  bool profile_change_pending_{false}; // Independent of the lifecycle/session gate.
  std::shared_ptr<RuntimeMotionProfile> runtime_profile_;
  uint64_t motion_session_{0};
  std::atomic<uint64_t> input_generation_{0};
  std::string base_frame_, tcp_frame_;
  size_t input_dim_;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  ocs2::vector_t target_;
  double time_{0.0}, last_time_{-1.0};
  ocs2::scalar_array_t times_;
  ocs2::vector_array_t poses_;
  geometry_msgs::msg::Twist twist_;
  std::chrono::steady_clock::time_point twist_received_{};
  bool twist_active_{false};
  double duration_{2.0}, interval_{0.04}, max_linear_{0.3}, max_angular_{1.0};
  double max_linear_acc_{1.0}, max_angular_acc_{2.0}, max_linear_jerk_{2.0},
      max_angular_jerk_{4.0};
  double continuous_max_deviation_{0.0};
  bool continuous_local_timing_{false};
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr reference_path_pub_; // Mock-only diagnostics.
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr base_reference_path_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr stamped_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr
      relative_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr continuous_path_sub_;
};
} // namespace zephyr::mpc
