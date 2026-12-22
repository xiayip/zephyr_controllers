// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <mpc_controller/control/UrdfMimic.h>
#include <ocs2_mobile_manipulator/MobileManipulatorPreComputation.h>
#include <ocs2_core/constraint/StateConstraint.h>
#include <ocs2_self_collision/SelfCollision.h>
#include <pinocchio/multibody/geometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <atomic>
#include <memory>
#include <mutex>
#include <limits>
#include <optional>

namespace zephyr::mpc {

// Read-only joints owned by another controller. A partial JointState never
// refreshes the age of a missing joint. Solver iterations latch one snapshot.
class CollisionJointFeedback {
public:
    struct Sample {
        ocs2::vector_t positions;
        std::vector<double> stamps;
        std::vector<int64_t> received_us;
        std::vector<bool> valid;
    };
    CollisionJointFeedback(std::vector<std::string> names, double timeout);
    void receive(const sensor_msgs::msg::JointState& message, double now, int64_t steady_us);
    std::shared_ptr<const Sample> latest() const { return std::atomic_load(&latest_); }
    bool fresh(const std::shared_ptr<const Sample>& sample, double now, int64_t steady_us) const;
    bool latch(std::shared_ptr<const Sample> sample, double now, int64_t steady_us);
    std::shared_ptr<const Sample> solverSample() const { return std::atomic_load(&solver_); }
private:
    std::vector<std::string> names_;
    double timeout_;
    std::mutex mutex_;
    std::shared_ptr<const Sample> latest_, solver_;
};

// Convert only closed, consistently wound convex meshes to equivalent Coal
// convex shapes at configuration time; concave/open meshes remain unchanged.
size_t accelerateConvexCollisionMeshes(pinocchio::GeometryModel& geometry);

// Query the real mesh BVHs for a conservative distance bound. Far pairs do not
// need nearest-point searches through every triangle. Close pairs still use
// OCS2's exact distance and gradient in the collision cost.
class CollisionProximity {
public:
    struct Violation {
        std::string first, second;
        double lower_bound, distance;
        bool contact;
    };
    // Only a positive separation certificate can skip the narrow phase.
    std::optional<Violation> violation(const ocs2::PinocchioInterface& pin, double minimum) const;
    CollisionProximity(ocs2::PinocchioGeometryInterface geometry, double threshold);
    CollisionProximity(const CollisionProximity& other);
    std::vector<double> lowerBounds(const ocs2::PinocchioInterface& pin, bool refine = true) const;
private:
    ocs2::PinocchioGeometryInterface geometry_;
    double threshold_;
    mutable pinocchio::GeometryData data_;
    pinocchio::GeometryModel bounds_geometry_;
    mutable std::unique_ptr<pinocchio::GeometryData> bounds_data_;
    std::vector<bool> bounded_pairs_;
};

// Collision kinematics retains observed joints and their URDF mimic chains.
// It does not add optimization variables or actuator command interfaces.
class ObservedCollisionModel {
public:
    ObservedCollisionModel(const ocs2::PinocchioInterface& controlled,
        const std::string& xml, bool mobile, std::vector<std::string> fixed,
        const std::vector<std::string>& observed);
    ocs2::vector_t configuration(const ocs2::vector_t& state, const ocs2::vector_t& observed) const;
    ocs2::PinocchioInterface pin;
    ocs2::matrix_t state_map, observed_map;
    ocs2::vector_t offset;
};

class ObservedCollisionPreComputation final : public ocs2::mobile_manipulator::MobileManipulatorPreComputation {
public:
    ObservedCollisionPreComputation(const ocs2::PinocchioInterface& controlled,
        const ocs2::mobile_manipulator::ManipulatorModelInfo& info,
        const ObservedCollisionModel& geometry, std::shared_ptr<CollisionJointFeedback> feedback);
    ObservedCollisionPreComputation* clone() const override;
    void request(ocs2::RequestSet request, double t, const ocs2::vector_t& x, const ocs2::vector_t& u) override;
    void requestFinal(ocs2::RequestSet request, double t, const ocs2::vector_t& x) override;
    const ocs2::PinocchioInterface& collisionKinematics() const { return geometry_.pin; }
private:
    void update(ocs2::RequestSet request, const ocs2::vector_t& state);
    ocs2::mobile_manipulator::ManipulatorModelInfo info_;
    ObservedCollisionModel geometry_;
    std::shared_ptr<CollisionJointFeedback> feedback_;
};

class ObservedCollisionConstraint final : public ocs2::StateConstraint {
public:
    ObservedCollisionConstraint(ocs2::PinocchioGeometryInterface geometry,
        double minimum_distance, ocs2::matrix_t state_map,
        double activation_distance = std::numeric_limits<double>::infinity());
    ObservedCollisionConstraint(const ObservedCollisionConstraint& other);
    ObservedCollisionConstraint* clone() const override { return new ObservedCollisionConstraint(*this); }
    size_t getNumConstraints(double) const override { return geometry_.getNumCollisionPairs(); }
    ocs2::vector_t getValue(double, const ocs2::vector_t&, const ocs2::PreComputation&) const override;
    ocs2::VectorFunctionLinearApproximation getLinearApproximation(
        double, const ocs2::vector_t&, const ocs2::PreComputation&) const override;
private:
    ocs2::VectorFunctionLinearApproximation evaluate(const ocs2::PinocchioInterface& pin, bool gradient) const;
    ocs2::PinocchioGeometryInterface geometry_;
    double minimum_, activation_;
    mutable pinocchio::GeometryData data_;
    std::unique_ptr<CollisionProximity> proximity_;
    ocs2::matrix_t state_map_;
};
}  // namespace zephyr::mpc
