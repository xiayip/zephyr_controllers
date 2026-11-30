#pragma once

#include <atomic>
#include <memory>
#include <string>
#include <vector>
#include "controller_interface/controller_interface.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace normalized_position_controller {
class NormalizedPositionController : public controller_interface::ControllerInterface {
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  using Message = std_msgs::msg::Float64MultiArray;
  struct Joint {
    double lower, upper, closed, open, velocity, reference{0.0}, measured{0.0};
    std::size_t command_index{0}, state_index{0};
  };
  bool read_positions();
  std::vector<std::string> names_;
  std::vector<Joint> joints_;
  std::atomic<bool> active_{false};
  realtime_tools::RealtimeBuffer<Message::SharedPtr> input_;
  rclcpp::Subscription<Message>::SharedPtr subscriber_;
  std::shared_ptr<realtime_tools::RealtimePublisher<Message>> state_publisher_;
};
}  // namespace normalized_position_controller
