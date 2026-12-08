// SPDX-License-Identifier: Apache-2.0
#include <mpc_controller/control/CtrlComponent.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/penalties/penalties/QuadraticPenalty.h>
#include <ocs2_core/soft_constraint/StateSoftConstraint.h>
#include <ocs2_ddp/GaussNewtonDDP_MPC.h>
#include <ocs2_mobile_manipulator/cost/QuadraticInputCost.h>
#include <ocs2_oc/rollout/TimeTriggeredRollout.h>
#include <boost/property_tree/info_parser.hpp>
#include <Eigen/Cholesky>
#include <set>
#include <ocs2_core/thread_support/ThreadPool.h>

namespace zephyr::mpc {
struct CtrlComponent::RuntimeConfiguration {
    ControllerConfiguration::Input input;
    bool collision;
    double offset, tracking, response, position_tolerance;
    std::vector<double> velocity, acceleration;
    JointPositionLimiter limiter;
    // Destroy MRT first: it borrows the solver.
    std::unique_ptr<MPC_BASE> solver;
    std::unique_ptr<MPC_MRT_Interface> mrt;
};

std::shared_ptr<CtrlComponent::RuntimeConfiguration> CtrlComponent::prepareRuntimeConfiguration(
    const std::vector<rclcpp::Parameter>& changes) {
    const auto parameter = [&](const std::string& name) {
        const auto it = std::find_if(changes.rbegin(), changes.rend(),
            [&](const auto& p) { return p.get_name() == name; });
        return it == changes.rend() ? node_->get_parameter(name) : *it;
    };
    auto next = std::make_shared<RuntimeConfiguration>();
    const auto input = parameter("reference_input.mode").as_string();
    if (input != "standard" && input != "pose_stream")
        throw std::invalid_argument("reference_input.mode must be standard or pose_stream");
    next->input = input == "standard" ? ControllerConfiguration::Input::Standard : ControllerConfiguration::Input::PoseStream;
    next->collision = parameter("collision_check.enabled").as_bool();
    if (next->collision && !interface_->isSelfCollisionEnabled())
        throw std::invalid_argument("collision_check.enabled requires collision geometry in the loaded model");
    next->offset = parameter("future_time_offset").as_double();
    if (!std::isfinite(next->offset) || next->offset < 0 || next->offset > 100)
        throw std::invalid_argument("future_time_offset must be finite and within [0, 100] cycles");
    next->velocity = parameter("output_policy.max_velocity").as_double_array();
    next->acceleration = parameter("output_policy.max_acceleration").as_double_array();
    next->tracking = parameter("output_policy.max_tracking_error").as_double();
    next->response = parameter("output_policy.reference_response_time").as_double();
    next->position_tolerance = parameter("output_policy.position_limit_tolerance").as_double();
    if (!std::isfinite(next->tracking) || next->tracking <= 0 || !std::isfinite(next->response) || next->response < 0)
        throw std::invalid_argument("Invalid output_policy tracking error or response time");
    if (!std::isfinite(next->position_tolerance) || next->position_tolerance < 0)
        throw std::invalid_argument("Invalid output_policy position limit tolerance");
    if (bounded_position_output_) {
        const auto& model = interface_->getPinocchioInterface().getModel();
        if (next->velocity.size() != joint_names_.size())
            throw std::invalid_argument("output_policy limits must cover all controlled joints");
        const auto& lower = model.lowerPositionLimit; const auto& upper = model.upperPositionLimit;
        next->limiter.configure(next->velocity, next->acceleration,
            {lower.data(), lower.data() + lower.size()}, {upper.data(), upper.data() + upper.size()},
            next->tracking, next->response, next->position_tolerance);
    }

    // Retain the parsed robot, generated dynamics, geometry and reference manager.
    // Only solver workspaces and weights change. No ROS node or hardware owner is reloaded.
    auto problem = *problem_template_;
    const auto& info = interface_->getManipulatorModelInfo();
    auto ddp_settings = interface_->ddpSettings();
    auto mpc_settings = interface_->mpcSettings();
    std::unique_ptr<TimeTriggeredRollout> new_rollout;
    const auto file = parameter("solver_config_file").as_string();
    if (!file.empty()) {
        boost::property_tree::ptree tree;
        boost::property_tree::read_info(file, tree);
        const std::set<std::string> sections{"ddp", "rollout", "mpc", "inputCost", "endEffector", "finalEndEffector"};
        for (const auto& child : tree)
            if (!sections.count(child.first))
                throw std::invalid_argument("solver_config_file cannot change model/constraints: " + child.first);
        for (const auto& section : sections) tree.get_child(section); // Complete, independent configurations.
        ddp_settings = ddp::loadSettings(file, "ddp", false);
        mpc_settings = ocs2::mpc::loadSettings(file, "mpc", false);
        auto rollout_settings = rollout::loadSettings(file, "rollout", false);
        const auto positive = [](double x) { return std::isfinite(x) && x > 0; };
        if (!positive(mpc_settings.timeHorizon_) || !positive(mpc_settings.solutionTimeWindow_) ||
            mpc_settings.solutionTimeWindow_ > mpc_settings.timeHorizon_ ||
            mpc_settings.timeHorizon_ > 10 || !positive(ddp_settings.timeStep_) ||
            !positive(rollout_settings.timeStep) || ddp_settings.nThreads_ < 1 || ddp_settings.nThreads_ > 16 ||
            ddp_settings.maxNumIterations_ < 1 || ddp_settings.maxNumIterations_ > 100)
            throw std::invalid_argument("Invalid solver horizon, step, iteration or thread settings");
        matrix_t R = matrix_t::Zero(info.inputDim, info.inputDim);
        const size_t base = info.inputDim - info.armDim;
        if (base) {
            matrix_t block = matrix_t::Zero(base, base);
            loadData::loadEigenMatrix(file, "inputCost.R.base." + modelTypeEnumToString(info.manipulatorModelType), block);
            R.topLeftCorner(base, base) = block;
        }
        matrix_t arm = matrix_t::Zero(info.armDim, info.armDim);
        loadData::loadEigenMatrix(file, "inputCost.R.arm", arm);
        R.bottomRightCorner(info.armDim, info.armDim) = arm;
        if (!R.allFinite() || !R.isApprox(R.transpose()) || Eigen::LLT<matrix_t>(R).info() != Eigen::Success)
            throw std::invalid_argument("inputCost.R must be finite, symmetric and positive definite");
        problem.costPtr->extract("inputCost");
        problem.costPtr->add("inputCost", std::make_unique<QuadraticInputCost>(R, info.stateDim));
        const auto reweight = [&](StateCostCollection& costs, const std::string& name) {
            const double position = tree.get<double>(name + ".muPosition");
            const double orientation = tree.get<double>(name + ".muOrientation");
            if (!positive(position) || !positive(orientation)) throw std::invalid_argument("TCP costs must be finite and positive");
            auto old = costs.extract(name);
            auto constraint = std::unique_ptr<StateConstraint>(dynamic_cast<StateSoftConstraint&>(*old).get().clone());
            std::vector<std::unique_ptr<PenaltyBase>> penalties;
            for (int i=0; i<6; ++i) penalties.push_back(std::make_unique<QuadraticPenalty>(i < 3 ? position : orientation));
            costs.add(name, std::make_unique<StateSoftConstraint>(std::move(constraint), std::move(penalties)));
        };
        reweight(*problem.stateSoftConstraintPtr, "endEffector");
        reweight(*problem.finalSoftConstraintPtr, "finalEndEffector");
        new_rollout = std::make_unique<TimeTriggeredRollout>(*problem.dynamicsPtr, rollout_settings);
    }
    if (!next->collision && interface_->isSelfCollisionEnabled()) problem.stateSoftConstraintPtr->extract("selfCollision");
    decorateProblem(problem, runtime_profile_, mobile_base_enabled_, info.stateDim, info.inputDim);
    problem.stateCostPtr->add("wholeBodyReference", std::make_unique<WholeBodyStateCost>(pose_reference_manager_->wholeBodyReference()));
    problem.finalCostPtr->add("wholeBodyReference", std::make_unique<WholeBodyStateCost>(pose_reference_manager_->wholeBodyReference()));
    // Preserve the existing DDP worker affinity when replacing solver workspaces.
    prepareThreadIsolation();
    struct ResetWorkerAffinity { ~ResetWorkerAffinity() { ocs2::ThreadPool::setLaunchWorkerCpuAffinity({}); } } reset_affinity;
    next->solver = std::make_unique<GaussNewtonDDP_MPC>(mpc_settings, ddp_settings,
        new_rollout ? *new_rollout : interface_->getRollout(), problem, interface_->getInitializer());
    next->solver->getSolverPtr()->setReferenceManager(pose_reference_manager_);
    next->solver->getSolverPtr()->addSynchronizedModule(runtime_profile_);
    next->mrt = std::make_unique<MPC_MRT_Interface>(*next->solver);
    next->mrt->addMrtObserver(runtime_profile_);
    return next;
}

void CtrlComponent::applyPendingRuntimeConfiguration() {
    std::lock_guard<std::mutex> lock(runtime_config_mutex_);
    runtime_updates_allowed_ = false;
    if (!pending_configuration_) return;
    auto next = std::move(pending_configuration_);
    mpc_mrt_interface_.reset();
    mpc_ = std::move(next->solver);
    mpc_mrt_interface_ = std::move(next->mrt);
    auto& config = pose_reference_manager_->mutableConfiguration();
    config.input = next->input;
    config.max_velocity = std::move(next->velocity); config.max_acceleration = std::move(next->acceleration);
    config.max_tracking_error = next->tracking; config.reference_response_time = next->response;
    config.position_limit_tolerance = next->position_tolerance;
    if (bounded_position_output_) position_limiter_ = std::move(next->limiter);
    future_time_offset_ = next->offset;
    collision_check_enabled_ = next->collision;
    policy_active_ = false;
    RCLCPP_INFO(node_->get_logger(), "Applied runtime parameters: input=%s, collision=%s, TCP=%s (model retained)",
        config.streaming() ? "pose_stream" : "standard", collision_check_enabled_ ? "on" : "off",
        interface_->getManipulatorModelInfo().eeFrame.c_str());
}
void CtrlComponent::allowRuntimeConfiguration() {
    std::lock_guard<std::mutex> lock(runtime_config_mutex_);
    runtime_updates_allowed_ = true;
}
}  // namespace zephyr::mpc
