#include "mock_hatch_controller/mock_hatch_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include "hardware_interface/component_parser.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace mock_hatch_controller {
using CB = controller_interface::CallbackReturn;
using RT = controller_interface::return_type;

double MockHatchController::now() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

CB MockHatchController::on_init() {
  auto_declare<std::vector<std::string>>("joints", {});
  auto_declare<std::vector<double>>("closed_positions", {});
  auto_declare<std::string>("action_name", "/hatch/move");
  auto_declare<double>("motion_timeout_sec", 20.0);
  auto_declare<double>("state_timeout_sec", 0.5);
  auto_declare<double>("position_tolerance", 0.001);
  return CB::SUCCESS;
}

CB MockHatchController::on_configure(const rclcpp_lifecycle::State &) {
  std::lock_guard<std::mutex> lock(callbacks_);
  active_.store(false);
  try {
    configure_joints();
    std::set<std::string> mock_joints;
    for (const auto & hardware : hardware_interface::parse_control_resources_from_urdf(get_robot_description())) {
      for (const auto & joint : hardware.joints) {
        if (std::find(names_.begin(), names_.end(), joint.name) == names_.end()) { continue; }
        if (hardware.hardware_plugin_name != "mock_components/GenericSystem") {
          throw std::invalid_argument("MockHatchController requires GenericSystem: " + joint.name);
        }
        mock_joints.insert(joint.name);
      }
    }
    if (mock_joints.size() != 2) { throw std::invalid_argument("Both door joints must belong to GenericSystem"); }
    timeout_ = get_node()->get_parameter("motion_timeout_sec").as_double();
    state_timeout_ = get_node()->get_parameter("state_timeout_sec").as_double();
    tolerance_ = get_node()->get_parameter("position_tolerance").as_double();
    for (double value : {timeout_, state_timeout_, tolerance_}) {
      if (!std::isfinite(value) || value <= 0) { throw std::invalid_argument("Invalid timeout/tolerance"); }
    }
    if (tolerance_ > 0.01) { throw std::invalid_argument("Position tolerance must not exceed 0.01"); }
    input_.initRT(Command{});
    snapshot_.set(Snapshot{});
    subscriber_ = get_node()->create_subscription<Message>("~/commands", rclcpp::QoS(1),
      [this](Message::SharedPtr message) { receive_command(std::move(message)); });
    state_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<Message>>(
        get_node()->create_publisher<Message>("~/state", rclcpp::QoS(1)));
    state_publisher_->msg_.data.resize(names_.size());
    auto options = rcl_action_server_get_default_options();
    options.result_timeout.nanoseconds = 30LL * 1000000000LL;
    server_ = rclcpp_action::create_server<Action>(
        get_node(), get_node()->get_parameter("action_name").as_string(),
        [](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal>) {
          // Return firmware-compatible error codes in results, including BUSY.
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](std::shared_ptr<Goal> goal) { return cancel(std::move(goal)); },
        [this](std::shared_ptr<Goal> goal) { accepted(std::move(goal)); }, options);
    monitor_ = get_node()->create_wall_timer(std::chrono::milliseconds(100), [this] { monitor(); });
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Mock hatch configuration: %s", error.what());
    return CB::ERROR;
  }
  return CB::SUCCESS;
}

CB MockHatchController::on_activate(const rclcpp_lifecycle::State &) {
  std::lock_guard<std::mutex> lock(callbacks_);
  active_.store(false);
  if (!assign_joints() || !read_positions() || !write_positions(nullptr, 0.0)) { return CB::ERROR; }
  command_ = Command{};
  input_.initRT(command_);
  state_ = Snapshot{};
  state_.stamp = now();
  state_.valid = true;
  for (std::size_t i = 0; i < 2; ++i) {
    state_.positions[i] = (joints_[i].measured - joints_[i].closed) / (joints_[i].open - joints_[i].closed);
  }
  stable_since_ = state_.stamp;
  stopping_ = RUNNING;
  snapshot_.set(state_);
  active_.store(true);
  return CB::SUCCESS;
}

CB MockHatchController::on_deactivate(const rclcpp_lifecycle::State &) {
  std::lock_guard<std::mutex> lock(callbacks_);
  active_.store(false);
  // Hold measured physical positions before releasing the interfaces.
  const bool held = read_positions() && write_positions(nullptr, 0.0);
  input_.initRT(Command{});
  auto state = snapshot_.get();
  state.stopped = false;  // No post-hold update is available during deactivation.
  if (goal_) {
    complete(goal_, state.code == Result::STATUS_STALE ? state.code : Result::STOPPED, state);
    goal_.reset();
  }
  snapshot_.set(Snapshot{});
  return held ? CB::SUCCESS : CB::ERROR;
}

CB MockHatchController::on_cleanup(const rclcpp_lifecycle::State &) {
  std::lock_guard<std::mutex> lock(callbacks_);
  active_.store(false);
  if (goal_) {
    auto state = snapshot_.get();
    state.stopped = false;
    complete(goal_, Result::STOPPED, state);
    goal_.reset();
  }
  monitor_.reset();
  server_.reset();
  subscriber_.reset();
  state_publisher_.reset();
  input_.initRT(Command{});
  snapshot_.set(Snapshot{});
  return CB::SUCCESS;
}

CB MockHatchController::on_shutdown(const rclcpp_lifecycle::State & previous) {
  if (active_.load()) { on_deactivate(previous); }
  return on_cleanup(previous);
}

CB MockHatchController::on_error(const rclcpp_lifecycle::State & previous) {
  return on_shutdown(previous);
}

bool MockHatchController::fresh(const Snapshot & state) const {
  return state.valid && now() - state.stamp <= state_timeout_;
}

void MockHatchController::receive_command(Message::SharedPtr message) {
  std::lock_guard<std::mutex> lock(callbacks_);
  if (!active_.load() || goal_) { return; }  // Action owns both joints until its result.
  Command command;
  command.sequence = ++next_sequence_;
  command.move = message->data.size() == 2 && std::all_of(
      message->data.begin(), message->data.end(), [](double p) { return std::isfinite(p) && p >= 0 && p <= 1; });
  if (command.move) { std::copy_n(message->data.begin(), 2, command.targets.begin()); }
  input_.writeFromNonRT(command);
}

void MockHatchController::accepted(std::shared_ptr<Goal> goal) {
  std::lock_guard<std::mutex> lock(callbacks_);
  const auto state = snapshot_.get();
  const auto request = goal->get_goal();
  uint16_t error = Result::OK;
  if (!active_.load()) { error = Result::NOT_READY; }
  else if (goal_) { error = Result::BUSY; }
  else if (request->operation != Action::Goal::MOVE) { error = Result::COMMAND_REJECTED; }
  else if (!std::isfinite(request->position) || request->position < 0 || request->position > 1) {
    error = Result::INVALID_TARGET;
  } else if (!fresh(state)) { error = Result::STATUS_STALE; }
  if (error != Result::OK) { complete(goal, error, state); return; }
  goal_ = goal;
  goal_sequence_ = ++next_sequence_;
  goal_started_ = now();
  Command command;
  command.sequence = command.goal = goal_sequence_;
  command.targets.fill(request->position);
  command.move = true;
  input_.writeFromNonRT(command);
}

rclcpp_action::CancelResponse MockHatchController::cancel(std::shared_ptr<Goal> goal) {
  std::lock_guard<std::mutex> lock(callbacks_);
  if (goal_ != goal) { return rclcpp_action::CancelResponse::REJECT; }
  Command hold;
  hold.sequence = ++next_sequence_;
  hold.goal = goal_sequence_;
  input_.writeFromNonRT(hold);
  return rclcpp_action::CancelResponse::ACCEPT;
}

std::shared_ptr<MockHatchController::Result> MockHatchController::result(
    uint16_t code, const Snapshot & state) const {
  auto output = std::make_shared<Result>();
  output->error_code = code;
  output->success = code == Result::OK;
  switch (code) {
    case Result::OK: output->message = "Both mock doors reached the target"; break;
    case Result::BUSY: output->message = "Another hatch goal is active"; break;
    case Result::NOT_READY: output->message = "Mock hatch controller is inactive"; break;
    case Result::INVALID_TARGET: output->message = "Position must be finite and in [0, 1]"; break;
    case Result::COMMAND_REJECTED: output->message = "Mock supports MOVE only; firmware maintenance is not simulated"; break;
    case Result::STATUS_STALE: output->message = "No valid, fresh controller feedback; hold requested"; break;
    case Result::TIMEOUT: output->message = "Mock motion timed out; holding both joints"; break;
    case Result::CANCELED: output->message = "Mock motion canceled; holding both joints"; break;
    case Result::STOPPED: output->message = "Controller deactivated; old goal will not resume"; break;
    default: output->message = "Mock joint command failed"; break;
  }
  output->position_valid = fresh(state);
  // B/C are two virtual actuators of HATCH, not a [hatch, cover] array.
  output->final_position.fill(output->position_valid ? static_cast<float>(state.positions[0]) :
                             std::numeric_limits<float>::quiet_NaN());
  output->stop_confirmed = output->position_valid && state.stopped;
  output->controller_state = output->success ? 3 : (output->stop_confirmed ? 4 : 2);
  return output;
}

void MockHatchController::complete(std::shared_ptr<Goal> goal, uint16_t code, const Snapshot & state) {
  if (goal->is_canceling()) { goal->canceled(result(Result::CANCELED, state)); }
  else if (code == Result::OK) { goal->succeed(result(code, state)); }
  else { goal->abort(result(code, state)); }
}

void MockHatchController::monitor() {
  std::lock_guard<std::mutex> lock(callbacks_);
  if (!goal_) { return; }
  const auto state = snapshot_.get();
  if (!fresh(state)) {
    Command hold;
    hold.sequence = ++next_sequence_;
    input_.writeFromNonRT(hold);  // Clear the old target even if updates later resume.
    complete(goal_, Result::STATUS_STALE, state);
    goal_.reset();
    return;
  }
  if (state.goal == goal_sequence_ && state.code != RUNNING) {
    complete(goal_, state.code, state);
    goal_.reset();
    return;
  }
  auto feedback = std::make_shared<Action::Feedback>();
  feedback->target_position = goal_->get_goal()->position;
  feedback->actuator_position.fill(static_cast<float>(state.positions[0]));
  feedback->position_valid = true;
  feedback->controller_state = 2;
  feedback->synchronization_error = 0.0f;
  feedback->elapsed_sec = static_cast<float>(now() - goal_started_);
  goal_->publish_feedback(feedback);
}

RT MockHatchController::update(const rclcpp::Time &, const rclcpp::Duration & period) {
  if (!active_.load()) { return RT::OK; }
  const double stamp = now();
  if (!read_positions()) {
    state_.valid = state_.stopped = false;
    state_.code = Result::STATUS_STALE;
    state_.stamp = stamp;
    snapshot_.try_set(state_);
    return RT::ERROR;
  }
  bool stationary = state_.valid;
  for (std::size_t i = 0; i < 2; ++i) {
    const auto & joint = joints_[i];
    const double p = (joint.measured - joint.closed) / (joint.open - joint.closed);
    stationary = stationary && std::abs(p - state_.positions[i]) <= 1e-6;
    state_.positions[i] = p;
  }
  if (!stationary || stamp - state_.stamp > state_timeout_) { stable_since_ = stamp; }
  state_.stamp = stamp;
  state_.valid = true;
  const auto incoming = *input_.readFromRT();
  if (incoming.sequence != command_.sequence) {
    command_ = incoming;
    state_.goal = command_.goal;
    state_.code = RUNNING;
    started_ = stable_since_ = stamp;
    stopping_ = command_.move ? RUNNING : command_.stop_code;
  }
  state_.stopped = stamp - stable_since_ >= 0.15;
  if (command_.goal && state_.code == RUNNING) {
    if (stopping_ == RUNNING && stamp - started_ >= timeout_) {
      stopping_ = Result::TIMEOUT;
      stable_since_ = stamp;
      state_.stopped = false;
    }
    if (state_.stopped) {
      if (stopping_ != RUNNING) { state_.code = stopping_; }
      else if (std::abs(state_.positions[0] - command_.targets[0]) <= tolerance_ &&
               std::abs(state_.positions[1] - command_.targets[1]) <= tolerance_) {
        state_.code = Result::OK;
      }
    }
  }
  const bool move = command_.move && state_.code == RUNNING && stopping_ == RUNNING;
  if (!write_positions(move ? command_.targets.data() : nullptr, period.seconds())) {
    state_.valid = state_.stopped = false;
    state_.code = Result::INTERNAL_ERROR;
    snapshot_.try_set(state_);
    return RT::ERROR;
  }
  snapshot_.try_set(state_);
  publish_state();
  return RT::OK;
}
}  // namespace mock_hatch_controller
PLUGINLIB_EXPORT_CLASS(mock_hatch_controller::MockHatchController, controller_interface::ControllerInterface)
