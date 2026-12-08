// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <ocs2_core/cost/StateCost.h>
#include <ocs2_mobile_manipulator/MobileManipulatorPreComputation.h>
#include <mpc_controller/control/ObservedCollision.h>
#include <ocs2_self_collision/PinocchioGeometryInterface.h>
#include <pinocchio/multibody/geometry.hpp>
#include <cmath>

namespace zephyr::mpc {

// A rigid shape moves by at most |dt| + ||R1-R0|| * radius. Reuse a
// separation certificate only when every pair is still outside the region
// in which OCS2's thresholded collision cost can be nonzero.
class ClearanceCost final : public ocs2::StateCost {
public:
    ClearanceCost(std::unique_ptr<ocs2::StateCost> exact, ocs2::PinocchioGeometryInterface geometry,
                  double activation)
        : exact_(std::move(exact)), geometry_(std::move(geometry)), proximity_(geometry_, activation + 1e-6), activation_(activation) {
        const auto& model = geometry_.getGeometryModel();
        for (const auto& pair : model.collisionPairs) {
            pairs_.emplace_back(registerShape(model.geometryObjects[pair.first], pair.first),
                                registerShape(model.geometryObjects[pair.second], pair.second));
        }
        anchors_.resize(shapes_.size());
        current_.resize(shapes_.size());
        travel_.resize(shapes_.size());
    }
    ClearanceCost* clone() const override {
        return new ClearanceCost(*this);
    }
    bool isActive(double t) const override { return exact_->isActive(t); }
    double getValue(double t, const ocs2::vector_t& x, const ocs2::TargetTrajectories& target,
                    const ocs2::PreComputation& pre) const override {
        return clear(pre) ? 0.0 : exact_->getValue(t, x, target, pre);
    }
    ocs2::ScalarFunctionQuadraticApproximation getQuadraticApproximation(
        double t, const ocs2::vector_t& x, const ocs2::TargetTrajectories& target,
        const ocs2::PreComputation& pre) const override {
        return clear(pre) ? ocs2::ScalarFunctionQuadraticApproximation::Zero(x.size())
                          : exact_->getQuadraticApproximation(t, x, target, pre);
    }
private:
    ClearanceCost(const ClearanceCost& other)
        : exact_(other.exact_->clone()), geometry_(other.geometry_), proximity_(other.proximity_), activation_(other.activation_),
          shapes_(other.shapes_), pairs_(other.pairs_), anchors_(shapes_.size()),
          current_(shapes_.size()), travel_(shapes_.size()) {}
    struct Shape { size_t id; pinocchio::JointIndex parent; pinocchio::SE3 placement; double radius; };
    size_t registerShape(const pinocchio::GeometryObject& g, size_t id) {
        for (size_t i = 0; i < shapes_.size(); ++i) if (shapes_[i].id == id) return i;
        // Coal primitives can have lazy local bounds. Compute them on a private
        // copy; OCS2 and the live collision watchdog share the source geometry.
        using Geometry = std::remove_reference_t<decltype(*g.geometry)>;
        const std::unique_ptr<Geometry> copy(g.geometry->clone());
        copy->computeLocalAABB();
        const auto& box = copy->aabb_local;
        const auto radius = box.max_.cwiseAbs().cwiseMax(box.min_.cwiseAbs()).norm();
        if (!std::isfinite(radius) || (box.min_.array() > box.max_.array()).any())
            throw std::invalid_argument("Invalid collision shape bounds");
        shapes_.push_back({id, g.parentJoint, g.placement, radius});
        return shapes_.size() - 1;
    }
    bool clear(const ocs2::PreComputation& pre) const {
        const auto* observed = dynamic_cast<const ObservedCollisionPreComputation*>(&pre);
        const auto& pin = observed ? observed->collisionKinematics() :
            ocs2::cast<ocs2::mobile_manipulator::MobileManipulatorPreComputation>(pre).getPinocchioInterface();
        for (size_t i = 0; i < shapes_.size(); ++i) {
            const auto& shape = shapes_[i];
            current_[i] = pin.getData().oMi[shape.parent] * shape.placement;
        }
        if (!clearances_.empty()) {
            for (size_t i = 0; i < shapes_.size(); ++i)
                travel_[i] = (current_[i].translation() - anchors_[i].translation()).norm() +
                    shapes_[i].radius * (current_[i].rotation() - anchors_[i].rotation()).norm();
            bool outside = true;
            for (size_t i = 0; i < pairs_.size(); ++i) {
                const auto [a, b] = pairs_[i];
                const double bound = travel_[a] + travel_[b];
                if (!(clearances_[i] - bound > activation_ + 1e-6)) outside = false;
                // Near the geometry the original cost always computes exact
                // distances. Avoid performing an additional refresh every call.
                if (clearances_[i] >= 0.0 && clearances_[i] + bound < activation_ - 1e-6)
                    return false;
            }
            if (outside) return true;
        }
        // Conservative lower bounds are enough to certify zero cost. Query
        // actual meshes; the original exact term handles the near field.
        auto distances = proximity_.lowerBounds(pin, false);
        if (distances.empty() || distances.size() != pairs_.size()) return false;
        clearances_.resize(distances.size());
        bool outside = true;
        for (size_t i = 0; i < distances.size(); ++i) {
            const double value = distances[i];
            if (!std::isfinite(value) || value < 0.) {
                clearances_.clear();
                return false;
            }
            clearances_[i] = value;
            outside = outside && value > activation_ + 1e-6;
        }
        anchors_ = current_;
        return outside;
    }
    std::unique_ptr<ocs2::StateCost> exact_;
    ocs2::PinocchioGeometryInterface geometry_;
    CollisionProximity proximity_;
    double activation_;
    std::vector<Shape> shapes_;
    std::vector<std::pair<size_t, size_t>> pairs_;
    mutable std::vector<pinocchio::SE3> anchors_, current_;
    mutable std::vector<double> clearances_, travel_;
};
}  // namespace zephyr::mpc
