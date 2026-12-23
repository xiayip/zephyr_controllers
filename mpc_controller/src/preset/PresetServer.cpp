// SPDX-License-Identifier: Apache-2.0
#include <mpc_controller/preset/PresetServer.h>
#include <mpc_controller/preset/PresetReference.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <zephyr_msgs/msg/controller_motion_status.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <pthread.h>
#include <thread>

namespace zephyr::mpc::preset {
using namespace std::chrono_literals;
using State = sensor_msgs::msg::JointState;
using Status = zephyr_msgs::msg::ControllerMotionStatus;
using Description = std_msgs::msg::String;
using Node = rclcpp_lifecycle::LifecycleNode;

namespace {
double measured(const State& s, const std::string& key) {
  auto it = std::find(s.name.begin(), s.name.end(), key);
  if (it == s.name.end() || s.name.size() != s.position.size() ||
      std::find(it + 1, s.name.end(), key) != s.name.end() || !std::isfinite(s.position[it - s.name.begin()]))
    throw std::runtime_error("Missing, duplicate or invalid measured " + key);
  return s.position[it - s.name.begin()];
}
rclcpp::ExecutorOptions options(const std::shared_ptr<Node>& node) {
  rclcpp::ExecutorOptions o;
  o.context = node->get_node_base_interface()->get_context();
  return o;
}
}  // namespace

struct PresetServer::Impl {
  std::shared_ptr<Node> node;
  PresetScenePtr scene;
  HatchGuard guard;
  rclcpp::CallbackGroup::SharedPtr services, feedback;
  rclcpp::executors::SingleThreadedExecutor worker, inputs;
  rclcpp::Subscription<State>::SharedPtr joints;
  rclcpp::Subscription<Status>::SharedPtr status;
  rclcpp::Subscription<Description>::SharedPtr description;
  rclcpp::Service<Generate>::SharedPtr plan;
  rclcpp::Service<Hatch>::SharedPtr sweep;
  rclcpp::Service<Overlap>::SharedPtr overlap;
  State::ConstSharedPtr state;
  Status::ConstSharedPtr motion;
  bool matched = false, invalidated = false;
  std::atomic<bool> stop{false};
  std::thread thread;

  Impl(std::shared_ptr<Node> n, PresetScenePtr model, const std::string& topic,
       std::function<TimedMotion()> snapshot)
      : node(std::move(n)), scene(std::move(model)), guard(scene),
        worker(options(node)), inputs(options(node)) {
    if (!scene || topic.empty())
      throw std::invalid_argument("Preset server requires observed geometry and joint topic");
    services = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    feedback = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    worker.add_callback_group(services, node->get_node_base_interface());
    inputs.add_callback_group(feedback, node->get_node_base_interface());
    rclcpp::SubscriptionOptions sub;
    sub.callback_group = feedback;
    joints = node->create_subscription<State>(
        topic, rclcpp::SensorDataQoS().keep_last(1),
        [this](State::ConstSharedPtr m) { state = std::move(m); }, sub);
    status = node->create_subscription<Status>(
        "~/motion_status", 1, [this](Status::ConstSharedPtr m) { motion = std::move(m); }, sub);
    description = node->create_subscription<Description>(
        "/robot_description", rclcpp::QoS(1).transient_local(),
        [this](Description::ConstSharedPtr m) {
          try {
            matched = matchesDescription(scene, m->data);
          } catch (const std::exception& e) {
            matched = false;
            RCLCPP_ERROR(node->get_logger(), "Preset description: %s", e.what());
          }
          if (!matched) {
            invalidated = true;
            RCLCPP_ERROR(node->get_logger(),
                         "Preset model differs from robot_description; reload MPC before planning");
          }
        },
        sub);
    plan = node->create_service<Generate>(
        "~/generate_preset_reference",
        [this](Generate::Request::SharedPtr req, Generate::Response::SharedPtr res) {
          respond(*res, true, [&](const Read& read) { return generate(scene, *req, read); });
        },
        rclcpp::ServicesQoS(), services);
    sweep = node->create_service<Hatch>(
        "~/check_preset_hatch",
        [this](Hatch::Request::SharedPtr req, Hatch::Response::SharedPtr res) {
          respond(*res, false, [&](const Read& read) { return guard.check(*req, read); });
        },
        rclcpp::ServicesQoS(), services);

    if (snapshot) {
      overlap = node->create_service<Overlap>(
          "~/begin_hatch_overlap",
          [this, snapshot = std::move(snapshot)](Overlap::Request::SharedPtr req,
                                                 Overlap::Response::SharedPtr res) {
            respond(*res, false, [&](const Read& read) { return guard.begin(req->goal_id, read, snapshot); });
          },
          rclcpp::ServicesQoS(), services);
    }

    // A single non-RT worker owns the input snapshots and all service callbacks.
    // It cannot stall the controller loop, MPC solver or stream watchdog executor.
    thread = std::thread([this] {
      sched_param normal{};
      if (pthread_setschedparam(pthread_self(), SCHED_OTHER, &normal) != 0) {
        RCLCPP_ERROR(node->get_logger(), "Cannot set preset worker to normal scheduling");
        return;
      }
      try {
        while (!stop && rclcpp::ok(node->get_node_base_interface()->get_context())) {
          inputs.spin_some();
          worker.spin_once(20ms);
        }
      } catch (const std::exception& e) {
        RCLCPP_ERROR(node->get_logger(), "Preset worker stopped: %s", e.what());
      }
    });
  }
  ~Impl() {
    stop = true;
    worker.cancel();
    if (thread.joinable()) thread.join();
  }
  bool fresh(const builtin_interfaces::msg::Time& t) const {
    auto age = node->now().nanoseconds() - rclcpp::Time(t).nanoseconds();
    return age >= 0 && age < kPresetFeedbackNs;
  }
  Measurement read(bool need_idle) {
    inputs.spin_some();
    if (stop) throw std::runtime_error("Preset worker is stopping");
    if (invalidated || !matched) throw std::runtime_error("Missing or mismatched MPC robot description");
    if (!state || !fresh(state->header.stamp))
      throw std::runtime_error("Missing or stale preset joint feedback");
    for (const char* topic : {description->get_topic_name(), joints->get_topic_name()}) {
      const auto n = node->count_publishers(topic);
      if (n != 1)
        throw std::runtime_error("Expected one publisher on " + std::string(topic) + ", found " +
                                 std::to_string(n));
    }
    if (need_idle && (!motion || !fresh(motion->header.stamp) || motion->state != Status::IDLE ||
                      !motion->feedback_valid || !motion->goal_id.empty()))
      throw std::runtime_error("Preset requires idle MPC with valid feedback");
    Measurement m{rclcpp::Time(state->header.stamp).nanoseconds(),
                  {},
                  measured(*state, "cargo_hatch_joint"),
                  measured(*state, "omni_picker_finger_joint")};
    for (int i = 1; i <= 6; ++i) m.arm.push_back(measured(*state, "joint" + std::to_string(i)));
    return m;
  }
  template <class Response, class Operation>
  void respond(Response& out, bool need_idle, Operation op) {
    try {
      out = op([this, need_idle] { return read(need_idle); });
    } catch (const std::exception& e) {
      out = Response{};
      out.message = e.what();
      RCLCPP_WARN(node->get_logger(), "Preset request rejected: %s", e.what());
    }
  }
};

PresetServer::PresetServer(std::shared_ptr<Node> node, PresetScenePtr scene, const std::string& topic,
                           std::function<TimedMotion()> snapshot)
    : impl_(std::make_unique<Impl>(std::move(node), std::move(scene), topic, std::move(snapshot))) {}
PresetServer::~PresetServer() = default;
}  // namespace zephyr::mpc::preset
