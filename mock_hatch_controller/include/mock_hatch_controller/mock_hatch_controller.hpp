#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include "controller_interface/controller_interface.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "realtime_tools/realtime_thread_safe_box.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "zephyr_msgs/action/move_hatch.hpp"

namespace mock_hatch_controller {
class MockHatchController : public controller_interface::ControllerInterface {
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_error(const rclcpp_lifecycle::State &) override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  using Message = std_msgs::msg::Float64MultiArray;
  struct Joint {
    double lower, upper, closed, open, velocity, reference{0.0}, measured{0.0};
    std::size_t command_index{0}, state_index{0};
  };
  void configure_joints();
  bool assign_joints();
  bool read_positions();
  bool write_positions(const double * targets, double dt);
  void publish_state();
  void receive_command(Message::SharedPtr message);
  std::vector<std::string> names_;
  std::vector<Joint> joints_;
  bool isaac_{false}, holding_{false};
  std::atomic<bool> active_{false};
  rclcpp::Subscription<Message>::SharedPtr subscriber_;
  std::shared_ptr<realtime_tools::RealtimePublisher<Message>> state_publisher_;

  using Action = zephyr_msgs::action::MoveHatch;
  using Result = Action::Result;
  using Goal = rclcpp_action::ServerGoalHandle<Action>;
  static constexpr uint16_t RUNNING = 65535;
  struct Command {
    uint64_t sequence{0}, goal{0};
    std::array<double, 2> targets{};
    bool move{false};
    uint16_t stop_code{Result::CANCELED};
  };
  struct Snapshot {
    std::array<double, 2> positions{};
    uint64_t goal{0};
    double stamp{0.0};  // Always steady time for the independent feedback watchdog.
    double motion_time{0.0};  // In Isaac, elapsed controller periods in simulation time.
    uint16_t code{RUNNING};
    bool valid{false}, stopped{false};
  };
  static double now();
  bool fresh(const Snapshot &) const;
  void accepted(std::shared_ptr<Goal> goal);
  rclcpp_action::CancelResponse cancel(std::shared_ptr<Goal> goal);
  void monitor();
  void complete(std::shared_ptr<Goal> goal, uint16_t code, const Snapshot & state);
  std::shared_ptr<Result> result(uint16_t code, const Snapshot & state) const;

  // Callback/lifecycle serialization only. update() never acquires this mutex
  // and never calls the action server or allocates action messages.
  std::mutex callbacks_;
  std::shared_ptr<Goal> goal_;
  uint64_t next_sequence_{0}, goal_sequence_{0};
  double goal_started_{0.0}, timeout_{20.0}, state_timeout_{0.5}, tolerance_{0.001};
  realtime_tools::RealtimeBuffer<Command> input_;
  realtime_tools::RealtimeThreadSafeBox<Snapshot> snapshot_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr monitor_;

  // Only the update thread accesses these while active.
  Command command_;
  Snapshot state_;
  std::array<double, 2> stable_positions_{};
  double started_{0.0}, stable_since_{0.0};
  uint16_t stopping_{RUNNING};
};
}  // namespace mock_hatch_controller
