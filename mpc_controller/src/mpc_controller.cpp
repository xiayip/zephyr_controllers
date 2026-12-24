// SPDX-License-Identifier: Apache-2.0
// Zephyr adaptation of fiveages-sim/arms_ros2_control; see UPSTREAM.md.
//
// Created for OCS2 Arm Controller
//

#include "mpc_controller/mpc_controller.h"
#include <algorithm>
#include <cerrno>
#include <system_error>
#include <pluginlib/class_list_macros.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <chrono>
#include <stdexcept>

#include <mpc_controller/runtime/MpcExecutionParams.hpp>
#include <pinocchio/algorithm/model.hpp>

namespace zephyr::mpc
{
    using namespace ocs2;
    using namespace ocs2::mobile_manipulator;
    namespace
    {
        // The upstream arm IK/FK helper accepts arm joints only. Lock chassis
        // coordinates in its own model and express its result in baseFrame.
        // The MPC and gravity models retain their original state dimensions.
        pinocchio::Model makeTcpKinematicsModel(
            const pinocchio::Model& full_model,
            const std::vector<std::string>& arm_joints, const std::string& base_frame)
        {
            std::vector<pinocchio::JointIndex> locked;
            for (pinocchio::JointIndex i = 1; i < full_model.joints.size(); ++i)
            {
                if (std::find(arm_joints.begin(), arm_joints.end(), full_model.names[i]) == arm_joints.end())
                {
                    locked.push_back(i);
                }
            }
            auto source = full_model;
            // A fixed camera joint may share its name with its BODY frame.
            // Pinocchio's reduction looks up frame names without a type filter.
            // Give only ambiguous non-BODY frames private names in this copy.
            for (pinocchio::FrameIndex i = 0; i < source.frames.size(); ++i)
            {
                auto& frame = source.frames[i];
                if (frame.type == pinocchio::BODY)
                {
                    continue;
                }
                for (pinocchio::FrameIndex j = 0; j < source.frames.size(); ++j)
                {
                    if (j != i && source.frames[j].name == frame.name)
                    {
                        frame.name = "__tcp_frame_" + std::to_string(i) + "_" + frame.name;
                        break;
                    }
                }
            }
            auto model = locked.empty() ? source :
                pinocchio::buildReducedModel(source, locked, pinocchio::neutral(source));
            if (model.nq != static_cast<int>(arm_joints.size()))
            {
                throw std::runtime_error("TCP kinematics model does not match configured arm joints");
            }
            const auto frame_id = model.getFrameId(base_frame);
            if (frame_id >= static_cast<pinocchio::FrameIndex>(model.nframes))
            {
                throw std::runtime_error("TCP kinematics base frame is absent from model");
            }
            pinocchio::Data data(model);
            pinocchio::framesForwardKinematics(model, data, pinocchio::neutral(model));
            const pinocchio::SE3 to_base = data.oMf[frame_id].inverse();
            for (pinocchio::JointIndex i = 1; i < model.joints.size(); ++i)
            {
                if (model.parents[i] == 0)
                {
                    model.jointPlacements[i] = to_base * model.jointPlacements[i];
                }
            }
            for (auto& frame : model.frames)
            {
                if (frame.parentJoint == 0)
                {
                    frame.placement = to_base * frame.placement;
                }
            }
            return model;
        }
    }
    using config_type = controller_interface::interface_configuration_type;

    controller_interface::InterfaceConfiguration mpc_controller::command_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration conf = {config_type::INDIVIDUAL, {}};
        const std::string prefix = command_prefix_.empty() ? "" : command_prefix_ + "/";
        conf.names.reserve(joint_names_.size() * command_interface_types_.size());
        for (const auto& joint_name : joint_names_)
        {
            for (const auto& interface_type : command_interface_types_)
            {
                conf.names.push_back(prefix + joint_name + "/" + interface_type);
            }
        }
        if (gripper_.enabled()) for (const auto* type : {"position", "velocity", "effort"})
            conf.names.push_back(gripper_.command_prefix + "/" + gripper_.joint + "/" + type);
        return conf;
    }

    controller_interface::InterfaceConfiguration mpc_controller::state_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration conf = {config_type::INDIVIDUAL, {}};

        conf.names.reserve(joint_names_.size() * state_interface_types_.size());
        for (const auto& joint_name : joint_names_)
        {
            for (const auto& interface_type : state_interface_types_)
            {
                conf.names.push_back(joint_name + "/" + interface_type);
            }
        }
        if (gripper_.enabled()) conf.names.push_back(gripper_.joint + "/position");
        return conf;
    }

    mpc_controller::~mpc_controller()
    {
        // The profile server also has callbacks on this executor. Join it before
        // either coordinator's members are destroyed, including an inactive unload.
        preset_server_.reset();
        if (motion_server_) motion_server_->shutdown();
    }

    controller_interface::return_type mpc_controller::update(
        const rclcpp::Time& time, const rclcpp::Duration& period)
    {
        ctrl_comp_->control_period_sec_ = period.seconds();
        ctrl_comp_->beginRtCycle();
        ctrl_comp_->applyRtLoopSchedulingOnce();
        bool valid;
        {
            auto scope = ctrl_comp_->rtScopeObs();
            valid = ctrl_comp_->updateObservation(time);
        }
        if (motion_runtime_->stream_enabled.load() &&
            (!std::isfinite(period.seconds()) || period.seconds() <= 0 || period.seconds() > 0.05))
            motion_fault_ = MotionStatus::POLICY_FAILED;
        if (motion_runtime_->streamExpired(motionSteadyNs())) {
            motion_runtime_->stream_enabled.store(false);
            // A stream timeout permits a guarded return. Never downgrade a
            // latched control fault to that recoverable reason.
            if (motion_fault_ == MotionStatus::NONE) motion_fault_ = MotionStatus::TIMED_OUT;
        }
        if (execution_->consumeFailure()) {
            motion_fault_ = MotionStatus::SOLVER_FAILED;
        }
        if (ctrl_comp_->pose_reference_manager_->consumeFailure()) {
            motion_fault_ = MotionStatus::REFERENCE_FAILED;
        }
        const auto collision = ctrl_comp_->collisionStatus();
        if (valid && (motion_fault_ == MotionStatus::NONE || motion_fault_ == MotionStatus::TIMED_OUT) &&
            collision != CollisionStatus::Safe && collision != CollisionStatus::Pending)
        {
            motion_fault_ = MotionStatus::COLLISION_BLOCKED;
            collision_feedback_fault_ = collision == CollisionStatus::FeedbackUnavailable;
            const char* reason = collision == CollisionStatus::Collision ? "collision" :
                collision == CollisionStatus::Invalid ? "collision check failed" :
                collision_feedback_fault_ ? "observed collision joint feedback unavailable" : "collision check stale";
            RCLCPP_ERROR(get_node()->get_logger(), "MPC fault: %s; resolve before lifecycle reactivation", reason);
        }
        // Restored feedback may reveal a real collision while we are holding.
        // Such a result must never inherit the transient-feedback recovery path.
        if (collision == CollisionStatus::Collision || collision == CollisionStatus::Invalid)
            collision_feedback_fault_ = false;
        const auto stop_token = motion_runtime_->stop_request.load();
        const bool action_stop = stop_token != motion_runtime_->stop_release.load();
        const bool handoff = motion_server_->holdingForHandoff(motion_runtime_->activation_epoch.load());
        bool held = false;
        bool ready = false;
        if (!valid || collision == CollisionStatus::Pending || motion_fault_ != MotionStatus::NONE ||
            action_stop || handoff)
        {
            held = execution_->hold();
        }
        else
        {
            const bool tracking = execution_->tick(time);
            // Output validation faults hold immediately and latch in this cycle.
            if (execution_->consumeFailure()) {
                motion_fault_ = MotionStatus::POLICY_FAILED;
            }
            ready = tracking && motion_fault_ == MotionStatus::NONE &&
                ctrl_comp_->policy_active_ && ctrl_comp_->profileOutputReady();
        }
        // One readiness calculation serves both input admission and status.
        // Do not reopen inputs if a stop arrived during this update cycle.
        ready = ready && !motion_runtime_->stopRequested();
        ctrl_comp_->pose_reference_manager_->setAcceptingTargets(ready);
        if (valid)
        {
            auto scope = ctrl_comp_->rtScopeViz();
            ctrl_comp_->maybeRequestVisualizationUpdate();
        }
        MotionSample sample;
        sample.pose = ctrl_comp_->measuredTcpPose();
        const auto& measured_state = ctrl_comp_->measuredState();
        if (measured_state.size() <= static_cast<int>(sample.whole_body_state.size())) {
            sample.whole_body_size = measured_state.size();
            std::copy_n(measured_state.data(), sample.whole_body_size, sample.whole_body_state.begin());
        }
        sample.speeds = ctrl_comp_->measuredMotionSpeeds();
        sample.gripper_speed = ctrl_comp_->measuredGripperSpeed();
        sample.stamp_ns = time.nanoseconds();
        sample.reference_time = time.seconds();
        sample.received_ns = motionSteadyNs();
        sample.valid = valid;
        sample.stop_ack = action_stop && held ? stop_token : 0;
        sample.activation_epoch = motion_runtime_->activation_epoch.load();
        const auto& profile = ctrl_comp_->runtime_profile_->activeConfig();
        // MRT observers retain their last slot across reset; do not advertise
        // that retired revision while waiting for the first replacement policy.
        sample.profile_revision = ctrl_comp_->policy_active_ ? profile.revision : 0;
        sample.profile_base_mode = profile.base_mode;
        sample.profile_tcp_cost_scale = profile.tcp_cost_scale;
        sample.profile_input_cost_scale = profile.input_cost_scale;
        sample.reason = motion_fault_.load();
        sample.collision_feedback_unavailable = collision_feedback_fault_;
        if (action_stop) sample.state = MotionStatus::STOPPING;
        else if (!valid) {
            sample.state = MotionStatus::FAULT;
            sample.reason = MotionStatus::FEEDBACK_UNAVAILABLE;
        } else if (sample.reason != MotionStatus::NONE) sample.state = MotionStatus::FAULT;
        else if (handoff) sample.state = MotionStatus::STOPPING;
        else sample.state = ready ?
            MotionStatus::IDLE : MotionStatus::INITIALIZING;
        motion_runtime_->samples.tryWrite(sample);
        ctrl_comp_->endRtCycle(ready ? "ocs2" : "holding");
        return controller_interface::return_type::OK;
    }

    controller_interface::CallbackReturn mpc_controller::on_init()
    {
        try
        {
            get_node()->get_parameter("update_rate", ctrl_interfaces_.frequency_);
            command_prefix_ = auto_declare<std::string>("command_prefix", command_prefix_);
            joint_names_ = auto_declare<std::vector<std::string>>("joints", joint_names_);
            gripper_.joint = auto_declare<std::string>("gripper.joint", "");
            gripper_.command_prefix = auto_declare<std::string>("gripper.command_prefix", "");
            gripper_.max_rate = auto_declare<double>("gripper.max_rate", 0.5);
            gripper_.speed_limit = auto_declare<double>("gripper.speed_limit", 0.5);
            gripper_.effort_limit = auto_declare<double>("gripper.effort_limit", 0.4);
            gripper_.weight = auto_declare<double>("gripper.weight", 10.0);
            gripper_.tolerance = auto_declare<double>("gripper.tolerance", 0.01);
            gripper_.validate();
            if (gripper_.enabled() && std::find(joint_names_.begin(), joint_names_.end(), gripper_.joint) != joint_names_.end())
                throw std::invalid_argument("Gripper must not appear in arm joints");
            command_interface_types_ = auto_declare<std::vector<std::string>>("command_interfaces", command_interface_types_);
            state_interface_types_ = auto_declare<std::vector<std::string>>("state_interfaces", state_interface_types_);
            ctrl_interfaces_.pd_gains_ = auto_declare<std::vector<double>>("pd_gains", ctrl_interfaces_.pd_gains_);
            auto_declare<int>("mpc_frequency", 0);
            KinematicsOptions ik_options;
            ik_options.group = auto_declare<std::string>("kinematics.group", "arm");
            ik_options.solver = auto_declare<std::string>("kinematics.solver", "auto");
            ik_options.max_iterations = auto_declare<int>("kinematics.max_iterations", 300);
            ik_options.tolerance = auto_declare<double>("kinematics.tolerance", 1e-4);
            ik_options.damping = auto_declare<double>("kinematics.damping", 0.01);
            ik_options.timeout = auto_declare<double>("kinematics.timeout", 0.1);
            ik_options.random_restart = auto_declare<bool>("kinematics.random_restart", false);
            ctrl_comp_ = std::make_shared<CtrlComponent>(get_node(), ctrl_interfaces_, motion_runtime_, gripper_);
            const auto& info = ctrl_comp_->interface_->getManipulatorModelInfo();
            const auto& source = ctrl_comp_->interface_->getPinocchioInterface().getModel();
            const auto model = makeTcpKinematicsModel(source, joint_names_, info.baseFrame);
            kinematics_ = std::make_shared<TcpKinematics>(model, joint_names_, info.eeFrame, info.baseFrame, ik_options);
            if (gripper_.enabled()) {
                auto all = joint_names_; all.push_back(gripper_.joint);
                for (const auto& relation : ctrl_comp_->gripper_mimic_) all.push_back(relation.joint);
                gripper_fk_ = std::make_shared<TcpKinematics>(makeTcpKinematicsModel(
                    ctrl_comp_->gripper_geometry_->getModel(), all, info.baseFrame),
                    all, info.eeFrame, info.baseFrame, ik_options);
            }
            execution_ = std::make_unique<MpcExecution>(ctrl_comp_, ctrl_interfaces_.frequency_);
            RCLCPP_INFO(get_node()->get_logger(), "Direct OCS2 controller initialized; TCP=%s", info.eeFrame.c_str());
            return CallbackReturn::SUCCESS;
        }
        catch (const std::exception& error)
        {
            RCLCPP_ERROR(get_node()->get_logger(), "MPC initialization failed: %s", error.what());
            return CallbackReturn::ERROR;
        }
    }

    controller_interface::CallbackReturn mpc_controller::on_configure(const rclcpp_lifecycle::State&)
    {
        if (!motion_server_) motion_server_ = std::make_unique<MotionActionServer>(
            get_node(), ctrl_comp_->pose_reference_manager_, motion_runtime_);
        if (!profile_server_) profile_server_ = std::make_unique<MotionProfileServer>(
            get_node(), ctrl_comp_->pose_reference_manager_, ctrl_comp_->runtime_profile_,
            motion_runtime_, motion_server_->callbackGroup());
        if (ctrl_comp_->preset_scene_ && !preset_server_)
            preset_server_ = std::make_unique<preset::PresetServer>(
                get_node(), ctrl_comp_->preset_scene_, ctrl_comp_->preset_joint_topic_,
                [this] { return motion_server_->timedMotion(); });
        fk_service_ = get_node()->create_service<moveit_msgs::srv::GetPositionFK>("~/compute_fk",
            [this](moveit_msgs::srv::GetPositionFK::Request::SharedPtr request,
                   moveit_msgs::srv::GetPositionFK::Response::SharedPtr response) {
                try {
                    const auto& names = request->robot_state.joint_state.name;
                    const bool has_gripper = gripper_fk_ && std::find(names.begin(), names.end(), gripper_.joint) != names.end();
                    if (has_gripper) {
                        auto expanded = *request;
                        auto& joints = expanded.robot_state.joint_state;
                        if (joints.name.size() != joint_names_.size()+1 || joints.position.size() != joints.name.size())
                            throw std::invalid_argument("FK requires all arm joints and one normalized closure");
                        const auto source = std::find(joints.name.begin(), joints.name.end(), gripper_.joint)-joints.name.begin();
                        const double closure = joints.position[source];
                        if (!GripperConfig::validPosition(closure)) throw std::invalid_argument("Invalid FK closure");
                        for (const auto& relation : ctrl_comp_->gripper_mimic_) {
                            joints.name.push_back(relation.joint);
                            joints.position.push_back(relation.multiplier*closure+relation.offset);
                        }
                        gripper_fk_->fk(expanded, *response);
                    } else {
                        kinematics_->fk(*request, *response);
                    }
                }
                catch (const std::exception& error) {
                    response->error_code.val = moveit_msgs::msg::MoveItErrorCodes::FAILURE;
                    response->error_code.message = error.what();
                }
            });
        ik_service_ = get_node()->create_service<moveit_msgs::srv::GetPositionIK>("~/compute_ik",
            [this](moveit_msgs::srv::GetPositionIK::Request::SharedPtr request,
                   moveit_msgs::srv::GetPositionIK::Response::SharedPtr response) {
                try { kinematics_->ik(*request, *response); }
                catch (const std::exception& error) {
                    response->error_code.val = moveit_msgs::msg::MoveItErrorCodes::FAILURE;
                    response->error_code.message = error.what();
                }
            });
        ctrl_comp_->pose_reference_manager_->setAcceptingTargets(false);
        return CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn mpc_controller::on_activate(
        const rclcpp_lifecycle::State& /*previous_state*/)
    {
        ctrl_comp_->applyPendingRuntimeConfiguration();
        motion_runtime_->stream_mode = ctrl_comp_->pose_reference_manager_->configuration().streaming();
        // clear out vectors in case of restart
        ctrl_interfaces_.clear();
        ctrl_comp_->stopMobileBase();

        // assign command interfaces
        for (auto& interface : command_interfaces_)
        {
            if (gripper_.enabled() && interface.get_name().rfind(gripper_.command_prefix + "/" + gripper_.joint + "/", 0) == 0) {
                const auto& name = interface.get_name();
                if (name == gripper_.command_prefix + "/" + gripper_.joint + "/position") ctrl_interfaces_.gripper_position = interface;
                else if (name == gripper_.command_prefix + "/" + gripper_.joint + "/velocity") ctrl_interfaces_.gripper_speed = interface;
                else if (name == gripper_.command_prefix + "/" + gripper_.joint + "/effort") ctrl_interfaces_.gripper_effort = interface;
                continue;
            }
            std::string interface_name = interface.get_interface_name();
            if (const size_t pos = interface_name.find('/'); pos != std::string::npos)
            {
                interface_name = interface_name.substr(pos + 1);
            }
            command_interface_map_.at(interface_name)->push_back(interface);
        }

        // assign state interfaces
        for (auto& interface : state_interfaces_)
        {
            if (gripper_.enabled() && interface.get_name() == gripper_.joint + "/position") {
                ctrl_interfaces_.gripper_position_state = interface;
                continue;
            }
            state_interface_map_.at(interface.get_interface_name())->push_back(interface);
        }

        // Auto-detect control mode based on available interfaces
        ctrl_interfaces_.detectAndSetControlMode();

        // Log detected control mode
        if (ctrl_interfaces_.control_mode_ == ControlMode::MIX)
        {
            RCLCPP_INFO(get_node()->get_logger(),
                        "Mixed control mode enabled - detected position, velocity, effort interfaces"
                        " (kp/kd optional)");
        }
        else
        {
            RCLCPP_INFO(get_node()->get_logger(),
                        "Position control mode enabled - standard position control interfaces detected");
        }

        std::vector<double> initial_positions;
        initial_positions.reserve(joint_names_.size());
        if (ctrl_interfaces_.joint_position_state_interface_.size() != joint_names_.size())
        {
            RCLCPP_ERROR(get_node()->get_logger(), "Cannot activate: joint position feedback is incomplete");
            return CallbackReturn::ERROR;
        }
        if (ctrl_interfaces_.joint_position_command_interface_.size() != joint_names_.size() ||
            (!ctrl_interfaces_.joint_velocity_command_interface_.empty() &&
             ctrl_interfaces_.joint_velocity_command_interface_.size() != joint_names_.size()))
        {
            RCLCPP_ERROR(get_node()->get_logger(), "Cannot activate: incomplete position/velocity commands");
            return CallbackReturn::ERROR;
        }
        for (const auto& interface : ctrl_interfaces_.joint_position_state_interface_)
        {
            const auto value = interface.get().get_optional();
            if (!value || !std::isfinite(*value))
            {
                RCLCPP_ERROR(get_node()->get_logger(), "Cannot activate: joint position feedback is invalid");
                return CallbackReturn::ERROR;
            }
            initial_positions.push_back(*value);
        }
        ctrl_interfaces_.last_sent_joint_positions_ = std::move(initial_positions);
        ctrl_comp_->resetOutputPolicy();
        if (gripper_.enabled()) {
            const auto position = ctrl_interfaces_.gripper_position_state ?
                ctrl_interfaces_.gripper_position_state->get().get_optional() : std::nullopt;
            ctrl_interfaces_.gripper_speed_limit = gripper_.speed_limit;
            ctrl_interfaces_.gripper_effort_limit = gripper_.effort_limit;
            if (!position || !GripperConfig::validPosition(*position) || !ctrl_interfaces_.writeGripper(*position)) {
                RCLCPP_ERROR(get_node()->get_logger(), "Cannot activate: invalid/incomplete gripper interfaces");
                return CallbackReturn::ERROR;
            }
        }
        if (ctrl_interfaces_.control_mode_ == ControlMode::MIX && ctrl_interfaces_.pd_gains_.size() >= 2)
        {
            for (auto& interface : ctrl_interfaces_.joint_kp_command_interface_)
                std::ignore = interface.get().set_value(ctrl_interfaces_.pd_gains_[0]);
            for (auto& interface : ctrl_interfaces_.joint_kd_command_interface_)
                std::ignore = interface.get().set_value(ctrl_interfaces_.pd_gains_[1]);
        }
        motion_fault_ = MotionStatus::NONE;
        collision_feedback_fault_ = false;
        ctrl_comp_->resetMeasuredMotion();
        ctrl_comp_->policy_active_ = false;
        execution_->start();
        motion_runtime_->activate();
        RCLCPP_INFO(get_node()->get_logger(), "OCS2 starts automatically once feedback and the first policy are ready");
        return CallbackReturn::SUCCESS;
    }

    void mpc_controller::stopExecution()
    {
        const auto activation_epoch = motion_runtime_->activation_epoch.load();
        const bool was_active = motion_runtime_->active.load();
        if (ctrl_comp_)
        {
            ctrl_comp_->pose_reference_manager_->setAcceptingTargets(false);
            if (was_active) ctrl_comp_->holdLastSentPositions();
        }
        if (execution_) execution_->stop();
        if (ctrl_comp_)
        {
            ctrl_comp_->stopVisualizationThread();
            ctrl_comp_->pose_reference_manager_->setAcceptingTargets(false);
            // Cleanup/reload of an inactive model owns no interfaces. In particular,
            // do not publish a base stop over another controller's live /cmd_vel.
            if (was_active)
            {
                if (ctrl_comp_->holdForDeactivation())
                    motion_runtime_->stopped_epoch.store(activation_epoch);
                else if (activation_epoch != 0 && motion_runtime_->stopped_epoch.load() != activation_epoch)
                    RCLCPP_ERROR(get_node()->get_logger(),
                        "Lifecycle hold was not confirmed; pending motion ownership remains locked");
            }
        }
        motion_runtime_->stream_enabled.store(false);
        motion_runtime_->active = false;
    }
    controller_interface::CallbackReturn mpc_controller::on_deactivate(const rclcpp_lifecycle::State&)
    {
        stopExecution();
        ctrl_comp_->holdLastSentPositions();
        release_interfaces();
        ctrl_interfaces_.clear();
        ctrl_comp_->allowRuntimeConfiguration();
        return CallbackReturn::SUCCESS;
    }
    controller_interface::CallbackReturn mpc_controller::on_cleanup(const rclcpp_lifecycle::State&)
    {
        stopExecution();
        preset_server_.reset();
        fk_service_.reset();
        ik_service_.reset();
        return CallbackReturn::SUCCESS;
    }
    controller_interface::CallbackReturn mpc_controller::on_error(const rclcpp_lifecycle::State&)
    {
        preset_server_.reset();
        stopExecution();
        return CallbackReturn::SUCCESS;
    }
    controller_interface::CallbackReturn mpc_controller::on_shutdown(const rclcpp_lifecycle::State&)
    {
        preset_server_.reset();
        stopExecution();
        return CallbackReturn::SUCCESS;
    }

// MPC worker scheduling belongs to this controller.

MpcExecution::MpcExecution(std::shared_ptr<CtrlComponent> component, double frequency)
    : component_(std::move(component))
{
    const auto node = component_->getNode();
    const auto params = runtime::computeMpcExecutionParams(
        frequency, node->get_parameter("mpc_frequency").as_int(), node->get_logger());
    period_sec_ = params.mpc_period_sec;
    component_->setMpcPeriodSec(period_sec_);
    if (sem_init(&work_available_, 0, 0) != 0)
        throw std::system_error(errno, std::generic_category(), "MPC worker semaphore");
}
MpcExecution::~MpcExecution()
{
    stop();
    sem_destroy(&work_available_);
}
void MpcExecution::start()
{
    stop();
    initialized_ = false;
    reference_reset_requested_ = false;
    failed_ = false;
    job_ = Job::Idle;
    running_ = true;
    worker_ = std::thread(&MpcExecution::workerLoop, this);
    component_->startVisualizationThread();
}
void MpcExecution::stop()
{
    running_ = false;
    if (worker_.joinable()) {
        sem_post(&work_available_);
        worker_.join();
    }
    job_ = Job::Idle;
    initialized_ = false;
}
bool MpcExecution::hold()
{
    auto expected = Job::Requested;
    job_.compare_exchange_strong(expected, Job::Idle, std::memory_order_acq_rel);
    if (initialized_) component_->clearTrajectoryVisualization();
    initialized_ = false;
    reference_reset_requested_ = false;
    return component_->holdLastSentPositions();
}
bool MpcExecution::requestSolve()
{
    auto expected = Job::Idle;
    if (!job_.compare_exchange_strong(expected, Job::Requested, std::memory_order_acq_rel)) return false;
    sem_post(&work_available_);
    return true;
}
bool MpcExecution::tick(const rclcpp::Time& time)
{
    if (!initialized_)
    {
        // An in-flight solve must finish before reset touches the solver.
        if (job_.load(std::memory_order_acquire) != Job::Idle)
        {
            component_->holdLastSentPositions();
            return false;
        }
        if (!reference_reset_requested_)
        {
            reference_reset_requested_ = component_->requestReferenceReset();
            component_->holdLastSentPositions();
            return false;
        }
        if (!component_->pose_reference_manager_->resetReady())
        {
            component_->holdLastSentPositions();
            return false;
        }
        reference_reset_requested_ = false;
        component_->resetMpc();
        component_->requestVisualizationUpdate();
        last_request_time_ = time;
        initialized_ = true;
        requestSolve();
    }
    if (!component_->initialPolicyReceived())
    {
        requestSolve();
        component_->holdLastSentPositions();
        return true;
    }
    if (!component_->evaluatePolicy(time))
    {
        hold();
        failed_.store(true, std::memory_order_release);
        return false;
    }
    // evaluatePolicy has supplied this cycle's measurement to MRT.
    if ((time - last_request_time_).seconds() >= period_sec_ && requestSolve())
        last_request_time_ = time;
    return true;
}
void MpcExecution::workerLoop()
{
    component_->applyWorkerThreadScheduling("MPC");
    for (;;)
    {
        int rc;
        do { rc = sem_wait(&work_available_); } while (rc == -1 && errno == EINTR);
        if (rc != 0) {
            failed_.store(true, std::memory_order_release);
            return;
        }
        if (!running_.load(std::memory_order_acquire)) return;
        auto expected = Job::Requested;
        if (!job_.compare_exchange_strong(expected, Job::Running, std::memory_order_acq_rel))
            continue;
        try { component_->advanceMpc(); }
        catch (const std::exception& error)
        {
            RCLCPP_ERROR(component_->getNode()->get_logger(), "MPC solve failed: %s", error.what());
            failed_.store(true, std::memory_order_release);
        }
        job_.store(Job::Idle, std::memory_order_release);
    }
}
}

PLUGINLIB_EXPORT_CLASS(zephyr::mpc::mpc_controller, controller_interface::ControllerInterface)
