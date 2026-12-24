#include "estimator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <stdexcept>

#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "rclcpp/parameter_client.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/wait_for_message.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"

namespace tcp_wrench_estimator {
using namespace std::chrono_literals;
using JointState = sensor_msgs::msg::JointState;
using MitState = control_msgs::msg::DynamicJointState;
using Wrench = geometry_msgs::msg::WrenchStamped;

namespace {
constexpr int64_t kAdapterMaxAgeNs = 38'000'000;
constexpr int64_t kMinSampleNs = 17'500'000; // ~50 Hz for 200 Hz joint feedback

std::size_t index_of(const std::vector<std::string> &names,
                     const std::string &name) {
  const auto it = std::find(names.begin(), names.end(), name);
  if (it == names.end() || std::find(it + 1, names.end(), name) != names.end())
    throw std::invalid_argument("Missing or duplicate field: " + name);
  return static_cast<std::size_t>(it - names.begin());
}
} // namespace

class WrenchPublisher {
public:
  explicit WrenchPublisher(const rclcpp::Node::SharedPtr &node) : node_(*node) {
    std_msgs::msg::String description;
    if (!rclcpp::wait_for_message(description, node, "robot_description", 15s,
                                  rclcpp::QoS(1).transient_local()))
      throw std::runtime_error("No robot description");

    rclcpp::SyncParametersClient client(node, "zephyr_arm_position_adapter");
    if (!client.wait_for_service(15s))
      throw std::runtime_error(
          "Position adapter parameter service unavailable");
    const auto params = client.get_parameters(
        {"joints", "gravity_compensation.gravity", "gravity_compensation.scale",
         "gravity_compensation.bias", "gravity_compensation.enabled"},
        5s);
    if (params.size() != 5 || !params[4].as_bool())
      throw std::runtime_error(
          "Missing or disabled position adapter gravity compensation");
    joints_ = params[0].as_string_array();
    model_ = std::make_unique<ArmModel>(
        description.data, joints_, params[1].as_double_array(),
        params[2].as_double_array(), params[3].as_double_array());

    tcp_output_ = node_.create_publisher<Wrench>("zephyr_arm/tcp_wrench", 5);
    flange_output_ =
        node_.create_publisher<Wrench>("zephyr_arm/flange_wrench", 5);
    adapter_ = node_.create_subscription<MitState>(
        "zephyr_arm_position_adapter/mit_state", rclcpp::SensorDataQoS(),
        [this](const MitState &msg) { adapter(msg); });
    feedback_ = node_.create_subscription<JointState>(
        "joint_states", rclcpp::SensorDataQoS(),
        [this](const JointState &msg) { sample(msg); });
  }

private:
  void adapter(const MitState &msg) {
    if (msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000U)
      return;
    const auto stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
    const auto now = node_.now().nanoseconds();
    if (stamp <= 0 || stamp > now || now - stamp > kResetNs)
      return;
    if (!references_.empty() && references_.back().first > now)
      references_.clear();
    if (!references_.empty() && stamp <= references_.back().first)
      return;
    Vector ff;
    try {
      for (std::size_t i = 0; i < joints_.size(); ++i) {
        const auto &row =
            msg.interface_values.at(index_of(msg.joint_names, joints_[i]));
        const auto factor =
            row.values.at(index_of(row.interface_names, "gravity_factor"));
        if (!std::isfinite(factor) || std::abs(factor - 1.0) > 0.001) {
          references_.clear();
          return;
        }
        ff[i] =
            row.values.at(index_of(row.interface_names, "feedforward_torque"));
      }
      if (!ff.allFinite())
        throw std::invalid_argument("Nonfinite MIT feedforward");
      references_.emplace_back(stamp, ff);
      if (references_.size() > 8)
        references_.pop_front();
    } catch (const std::exception &e) {
      references_.clear();
      RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000,
                           "Invalid adapter state: %s", e.what());
    }
  }

  void sample(const JointState &msg) {
    const auto now = node_.now().nanoseconds();
    if (msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000U)
      return;
    const auto stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
    if (stamp <= 0 || stamp > now || now - stamp > kResetNs)
      return;
    if (now < last_sample_) {
      references_.clear();
      estimator_.reset();
      last_sample_ = 0;
    }
    if (last_sample_ && stamp - last_sample_ < kMinSampleNs)
      return;

    try {
      Vector q, effort;
      for (std::size_t i = 0; i < joints_.size(); ++i) {
        const auto index = index_of(msg.name, joints_[i]);
        q[i] = msg.position.at(index);
        effort[i] = msg.effort.at(index);
      }
      if (!q.allFinite() || !effort.allFinite())
        throw std::invalid_argument("Nonfinite arm feedback");

      std::optional<Vector> ff;
      for (auto it = references_.rbegin(); it != references_.rend(); ++it) {
        if (it->first <= stamp && stamp - it->first <= kAdapterMaxAgeNs) {
          ff = it->second;
          break;
        }
      }
      const auto result =
          estimator_.update(stamp, model_->evaluate(q), effort, ff);
      if (!result)
        return;
      if (!using_adapter_ || *using_adapter_ != ff.has_value()) {
        if (ff)
          RCLCPP_INFO(node_.get_logger(), "Using position adapter feedforward");
        else
          RCLCPP_WARN(node_.get_logger(), "Using gravity model only. Support "
                                          "or damping can bias the wrench.");
        using_adapter_ = ff.has_value();
      }
      if (result->near_singular)
        RCLCPP_WARN_THROTTLE(
            node_.get_logger(), *node_.get_clock(), 5000,
            "Near singular configuration: TCP wrench is poorly constrained");

      const auto message = [&msg](const char *frame, const Vector &w) {
        Wrench out;
        out.header.stamp = msg.header.stamp;
        out.header.frame_id = frame;
        out.wrench.force.x = w[0];
        out.wrench.force.y = w[1];
        out.wrench.force.z = w[2];
        out.wrench.torque.x = w[3];
        out.wrench.torque.y = w[4];
        out.wrench.torque.z = w[5];
        return out;
      };
      tcp_output_->publish(message(kTcp, result->wrench));
      flange_output_->publish(
          message(kFlange, model_->flangeWrench(result->wrench)));
      last_sample_ = stamp;
    } catch (const std::exception &e) {
      RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000,
                           "Skipping TCP wrench sample: %s", e.what());
    }
  }

  rclcpp::Node &node_;
  std::vector<std::string> joints_;
  std::unique_ptr<ArmModel> model_;
  Estimator estimator_;
  std::deque<std::pair<int64_t, Vector>> references_;
  std::optional<bool> using_adapter_;
  int64_t last_sample_{0};
  rclcpp::Publisher<Wrench>::SharedPtr tcp_output_, flange_output_;
  rclcpp::Subscription<MitState>::SharedPtr adapter_;
  rclcpp::Subscription<JointState>::SharedPtr feedback_;
};
} // namespace tcp_wrench_estimator

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("tcp_wrench_estimator");
  int status = 0;
  try {
    tcp_wrench_estimator::WrenchPublisher publisher(node);
    rclcpp::spin(node);
  } catch (const std::exception &e) {
    RCLCPP_ERROR(node->get_logger(), "%s", e.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
