// SPDX-License-Identifier: Apache-2.0
#include <mpc_controller/control/ObservedCollision.h>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/geometry.hpp>
#include <pinocchio/collision/collision.hpp>
#include <pinocchio/collision/distance.hpp>
#include <coal/BVH/BVH_model.h>
#include <coal/shape/geometric_shapes.h>
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>

namespace zephyr::mpc {
using namespace ocs2;

CollisionJointFeedback::CollisionJointFeedback(std::vector<std::string> names, double timeout)
    : names_(std::move(names)), timeout_(timeout) {
    if (names_.empty() || std::set<std::string>(names_.begin(), names_.end()).size() != names_.size() ||
        !std::isfinite(timeout_) || timeout_ <= 0)
        throw std::invalid_argument("Invalid observed collision joints or feedback timeout");
    auto initial = std::make_shared<Sample>();
    initial->positions = vector_t::Zero(names_.size());
    initial->stamps.resize(names_.size()); initial->received_us.resize(names_.size());
    initial->valid.resize(names_.size(), false);
    latest_ = solver_ = std::move(initial);
}

void CollisionJointFeedback::receive(const sensor_msgs::msg::JointState& message, double now, int64_t steady_us) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto next = std::make_shared<Sample>(*latest());
    const double stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9;
    bool changed = false;
    for (size_t i = 0; i < names_.size(); ++i) {
        const auto it = std::find(message.name.begin(), message.name.end(), names_[i]);
        if (it == message.name.end()) continue;
        // Ignore reordered old packets without extending the previous receipt time.
        if (next->valid[i] && stamp < next->stamps[i]) continue;
        const size_t index = it - message.name.begin();
        const bool valid = std::count(message.name.begin(), message.name.end(), names_[i]) == 1 &&
            index < message.position.size() && std::isfinite(message.position[index]) &&
            std::isfinite(now) && now >= stamp && now - stamp <= timeout_;
        if (valid && next->valid[i] && stamp == next->stamps[i]) continue;
        next->valid[i] = valid;
        if (next->valid[i]) next->positions[i] = message.position[index];
        next->stamps[i] = stamp; next->received_us[i] = steady_us; changed = true;
    }
    if (changed) std::atomic_store(&latest_, std::shared_ptr<const Sample>(std::move(next)));
}

bool CollisionJointFeedback::fresh(const std::shared_ptr<const Sample>& sample, double now, int64_t steady_us) const {
    if (!sample || !std::isfinite(now)) return false;
    for (size_t i = 0; i < names_.size(); ++i)
        if (!sample->valid[i] || now < sample->stamps[i] || now - sample->stamps[i] > timeout_ ||
            steady_us < sample->received_us[i] || (steady_us - sample->received_us[i]) * 1e-6 > timeout_)
            return false;
    return true;
}

bool CollisionJointFeedback::latch(std::shared_ptr<const Sample> sample, double now, int64_t steady_us) {
    if (!fresh(sample, now, steady_us)) return false;
    std::atomic_store(&solver_, std::move(sample));
    return true;
}

CollisionProximity::CollisionProximity(PinocchioGeometryInterface geometry, double threshold)
    : geometry_(std::move(geometry)), threshold_(threshold), data_(geometry_.getGeometryModel()),
      bounds_geometry_(geometry_.getGeometryModel()) {
    if (!std::isfinite(threshold_) || threshold_ < 0.)
        throw std::invalid_argument("Invalid collision proximity threshold");
    for (auto& request : data_.collisionRequests) {
        // Keep distances in the original geometry. Inflating every triangle
        // with security_margin is both expensive and changes the BVH bounds.
        request.security_margin = 0.;
        request.enable_contact = false;
        request.break_distance = threshold_;
    }
    // A small mesh's local box can certify separation from a large concave
    // mesh much faster than triangle/triangle search. It is only a query bound:
    // if it cannot prove separation, check the original meshes below.
    const auto& original = geometry_.getGeometryModel();
    std::set<size_t> bounded;
    std::map<size_t, coal::AABB> mesh_bounds;
    const auto mesh = [&](size_t id) {
        return dynamic_cast<const coal::BVHModelBase*>(original.geometryObjects[id].geometry.get());
    };
    for (const auto& pair : original.collisionPairs) {
        for (size_t id : {pair.first, pair.second}) {
            if (!mesh(id) || mesh_bounds.count(id)) continue;
            // Loaded meshes can have lazy local bounds. Compute on a private
            // copy; the original geometry is shared with OCS2 and other workers.
            std::unique_ptr<coal::CollisionGeometry> copy(original.geometryObjects[id].geometry->clone());
            copy->computeLocalAABB();
            mesh_bounds.emplace(id, copy->aabb_local);
        }
    }
    const auto volume = [&](size_t id) {
        const auto& aabb = mesh_bounds.at(id);
        return (aabb.max_ - aabb.min_).prod();
    };
    for (const auto& pair : original.collisionPairs) {
        const bool a = mesh(pair.first), b = mesh(pair.second);
        if (a || b) bounded.insert(a && (!b || volume(pair.first) <= volume(pair.second)) ? pair.first : pair.second);
    }
    std::set<size_t> accelerated;
    for (size_t id : bounded) {
        auto& object = bounds_geometry_.geometryObjects[id];
        const auto& box = mesh_bounds.at(id);
        const Eigen::Vector3d size = box.max_ - box.min_;
        if (!size.allFinite() || (size.array() < 0.).any())
            throw std::invalid_argument("Invalid mesh bounds for proximity checking");
        if ((size.array() == 0.).any()) continue; // valid planar meshes use the original query
        object.placement.translation() += object.placement.rotation() * (.5 * (box.max_ + box.min_));
        object.geometry = std::make_shared<coal::Box>(size);
        accelerated.insert(id);
    }
    for (const auto& pair : original.collisionPairs)
        bounded_pairs_.push_back(accelerated.count(pair.first) || accelerated.count(pair.second));
    if (!accelerated.empty()) bounds_data_ = std::make_unique<pinocchio::GeometryData>(bounds_geometry_);
}
CollisionProximity::CollisionProximity(const CollisionProximity& other)
    : CollisionProximity(other.geometry_, other.threshold_) {}

std::vector<double> CollisionProximity::lowerBounds(const PinocchioInterface& pin, bool refine) const {
    const auto& geometry = geometry_.getGeometryModel();
    pinocchio::updateGeometryPlacements(pin.getModel(), pin.getData(), geometry, data_);
    if (bounds_data_)
        pinocchio::updateGeometryPlacements(pin.getModel(), pin.getData(), bounds_geometry_, *bounds_data_);
    std::vector<double> bounds;
    bounds.reserve(geometry.collisionPairs.size());
    for (size_t i = 0; i < geometry.collisionPairs.size(); ++i) {
        if (bounded_pairs_[i]) {
            const auto& result = pinocchio::computeDistance(bounds_geometry_, *bounds_data_, i);
            if (std::isfinite(result.min_distance) && result.min_distance != std::numeric_limits<double>::max() &&
                (!refine || result.min_distance > threshold_)) {
                bounds.push_back(result.min_distance);
                continue;
            }
        }
        const bool contact = pinocchio::computeCollision(geometry, data_, i);
        const double bound = data_.collisionResults[i].distance_lower_bound;
        if (!std::isfinite(bound) || bound == std::numeric_limits<double>::max())
            throw std::runtime_error("Invalid collision distance bound");
        bounds.push_back(contact ? std::min(0., bound) : bound);
    }
    return bounds;
}

std::optional<CollisionProximity::Violation> CollisionProximity::violation(
    const PinocchioInterface& pin, double minimum) const {
    if (!std::isfinite(minimum) || minimum < 0. || minimum > threshold_)
        throw std::invalid_argument("Invalid collision monitor distance");
    const auto& model = geometry_.getGeometryModel();
    // lowerBounds updates data_ using this same measured/commanded snapshot.
    // A box can only short-circuit above threshold_, so collisionResults is
    // current for every candidate below. Never infer contact from a low bound.
    const auto bounds = lowerBounds(pin);
    if (bounds.empty()) throw std::runtime_error("No monitored collision pairs");
    for (size_t i = 0; i < bounds.size(); ++i) {
        if (bounds[i] > threshold_) continue;
        const bool contact = data_.collisionResults[i].isCollision();
        const double distance = contact ? 0. : pinocchio::computeDistance(model, data_, i).min_distance;
        if (!std::isfinite(distance) || distance == std::numeric_limits<double>::max())
            throw std::runtime_error("Invalid exact collision distance");
        if (distance > minimum) continue;
        const auto& pair = model.collisionPairs[i];
        const auto name = [&](size_t index) {
            return pin.getModel().frames.at(model.geometryObjects.at(index).parentFrame).name;
        };
        return Violation{name(pair.first), name(pair.second), bounds[i], distance, contact};
    }
    return std::nullopt;
}

namespace {
PinocchioInterface makeObservedModel(const std::string& xml, bool mobile,
                                    std::vector<std::string> fixed, const std::vector<std::string>& observed) {
    const auto mimic = readMimicRelations(xml);
    fixed.erase(std::remove_if(fixed.begin(), fixed.end(), [&](const auto& name) {
        if (std::find(observed.begin(), observed.end(), name) != observed.end()) return true;
        return std::any_of(mimic.begin(), mimic.end(), [&](const auto& r) {
            return r.joint == name && std::find(observed.begin(), observed.end(), r.source) != observed.end();
        });
    }), fixed.end());
    return makeMimicGeometry(xml, mobile, fixed);
}
}

ObservedCollisionModel::ObservedCollisionModel(const PinocchioInterface& controlled,
    const std::string& xml, bool mobile, std::vector<std::string> fixed, const std::vector<std::string>& observed)
    : pin(makeObservedModel(xml, mobile, std::move(fixed), observed)) {
    const auto& model = pin.getModel(); const auto& input = controlled.getModel();
    const auto mimic = readMimicRelations(xml);
    if (model.nq != model.nv || input.nq != input.nv)
        throw std::invalid_argument("Observed collision geometry requires scalar/planar coordinates");
    std::set<std::string> unique;
    for (const auto& name : observed) {
        const auto id = model.getJointId(name);
        if (!unique.insert(name).second || input.existJointName(name) || !model.existJointName(name) ||
            model.joints[id].nq() != 1 ||
            std::any_of(mimic.begin(), mimic.end(), [&](const auto& r) { return r.joint == name; }))
            throw std::invalid_argument("Observed collision joint must be independent and uncontrolled: " + name);
    }
    state_map = matrix_t::Zero(model.nq, input.nq);
    observed_map = matrix_t::Zero(model.nq, observed.size()); offset = vector_t::Zero(model.nq);
    for (pinocchio::JointIndex id = 1; id < model.joints.size(); ++id) {
        const auto& joint = model.joints[id]; const auto& name = model.names[id];
        const auto relation = std::find_if(mimic.begin(), mimic.end(), [&](const auto& r) { return r.joint == name; });
        const auto source = relation == mimic.end() ? name : relation->source;
        const double multiplier = relation == mimic.end() ? 1. : relation->multiplier;
        const auto external = std::find(observed.begin(), observed.end(), source);
        if (external != observed.end()) {
            if (joint.nq() != 1) throw std::invalid_argument("Observed mimic joint must be scalar");
            observed_map(joint.idx_q(), external - observed.begin()) = multiplier;
        } else if (input.existJointName(source)) {
            const auto& driver = input.joints[input.getJointId(source)];
            if (joint.nq() != driver.nq()) throw std::invalid_argument("Collision coordinate mismatch: " + name);
            state_map.block(joint.idx_q(), driver.idx_q(), joint.nq(), driver.nq()).diagonal().setConstant(multiplier);
        } else throw std::invalid_argument("Unmapped collision joint: " + name);
        if (relation != mimic.end()) offset[joint.idx_q()] = relation->offset;
    }
}

vector_t ObservedCollisionModel::configuration(const vector_t& state, const vector_t& observed) const {
    if (state.size() != state_map.cols() || observed.size() != observed_map.cols() ||
        !state.allFinite() || !observed.allFinite()) throw std::invalid_argument("Invalid collision configuration");
    return state_map * state + observed_map * observed + offset;
}

ObservedCollisionPreComputation::ObservedCollisionPreComputation(const PinocchioInterface& controlled,
    const mobile_manipulator::ManipulatorModelInfo& info, const ObservedCollisionModel& geometry,
    std::shared_ptr<CollisionJointFeedback> feedback)
    : MobileManipulatorPreComputation(controlled, info), info_(info), geometry_(geometry), feedback_(std::move(feedback)) {}

ObservedCollisionPreComputation* ObservedCollisionPreComputation::clone() const {
    return new ObservedCollisionPreComputation(getPinocchioInterface(), info_, geometry_, feedback_);
}
void ObservedCollisionPreComputation::update(RequestSet request, const vector_t& state) {
    if (!request.containsAny(Request::Cost + Request::Constraint + Request::SoftConstraint)) return;
    const auto q = geometry_.configuration(state, feedback_->solverSample()->positions);
    const auto& model = geometry_.pin.getModel(); auto& data = geometry_.pin.getData();
    pinocchio::forwardKinematics(model, data, q);
    if (request.contains(Request::Approximation)) pinocchio::computeJointJacobians(model, data);
    pinocchio::updateFramePlacements(model, data);
}
void ObservedCollisionPreComputation::request(RequestSet request, double t, const vector_t& x, const vector_t& u) {
    MobileManipulatorPreComputation::request(request, t, x, u); update(request, x);
}
void ObservedCollisionPreComputation::requestFinal(RequestSet request, double t, const vector_t& x) {
    MobileManipulatorPreComputation::requestFinal(request, t, x); update(request, x);
}

ObservedCollisionConstraint::ObservedCollisionConstraint(PinocchioGeometryInterface geometry,
    double minimum_distance, matrix_t state_map, double activation_distance)
    : StateConstraint(ConstraintOrder::Linear), geometry_(std::move(geometry)),
      minimum_(minimum_distance), activation_(activation_distance), data_(geometry_.getGeometryModel()),
      state_map_(std::move(state_map)) {
    if (!std::isfinite(minimum_) || minimum_ < 0. || !(activation_ > minimum_))
        throw std::invalid_argument("Invalid observed collision distance thresholds");
    if (std::isfinite(activation_)) proximity_ = std::make_unique<CollisionProximity>(geometry_, activation_);
}
ObservedCollisionConstraint::ObservedCollisionConstraint(const ObservedCollisionConstraint& other)
    : ObservedCollisionConstraint(other.geometry_, other.minimum_, other.state_map_, other.activation_) {}
vector_t ObservedCollisionConstraint::getValue(double, const vector_t&, const PreComputation& pre) const {
    return evaluate(dynamic_cast<const ObservedCollisionPreComputation&>(pre).collisionKinematics(), false).f;
}
VectorFunctionLinearApproximation ObservedCollisionConstraint::getLinearApproximation(
    double, const vector_t&, const PreComputation& pre) const {
    return evaluate(dynamic_cast<const ObservedCollisionPreComputation&>(pre).collisionKinematics(), true);
}

VectorFunctionLinearApproximation ObservedCollisionConstraint::evaluate(const PinocchioInterface& pin, bool gradient) const {
    const auto& geometry = geometry_.getGeometryModel();
    auto out = VectorFunctionLinearApproximation::Zero(geometry.collisionPairs.size(), state_map_.cols());
    const auto bounds = proximity_ ? proximity_->lowerBounds(pin, false) : std::vector<double>{};
    pinocchio::updateGeometryPlacements(pin.getModel(), pin.getData(), geometry, data_);
    for (size_t i = 0; i < geometry.collisionPairs.size(); ++i) {
        // Saturation is valid with the matching thresholded penalty: both its
        // value and derivatives vanish beyond activation. A close pair must
        // not force exact triangle searches for every other, distant pair.
        if (proximity_ && bounds[i] > activation_) {
            out.f[i] = activation_ - minimum_;
            continue;
        }
        const auto& distance = pinocchio::computeDistance(geometry, data_, i);
        if (!std::isfinite(distance.min_distance)) throw std::runtime_error("Invalid collision distance");
        out.f[i] = std::min(distance.min_distance, activation_) - minimum_;
        if (!gradient || distance.min_distance >= activation_) continue;
        Eigen::Vector3d normal = distance.nearest_points[1] - distance.nearest_points[0];
        if (normal.norm() > 1e-9) normal *= (distance.min_distance >= 0. ? 1. : -1.) / normal.norm();
        else normal = distance.normal;
        if (!normal.allFinite() || normal.norm() < 1e-9) throw std::runtime_error("Invalid collision contact normal");
        normal.normalize();
        const auto& pair = geometry.collisionPairs[i];
        for (int side = 0; side < 2; ++side) {
            const auto joint = geometry.geometryObjects[side ? pair.second : pair.first].parentJoint;
            matrix_t jacobian = matrix_t::Zero(6, pin.getModel().nv);
            pinocchio::getJointJacobian(pin.getModel(), pin.getData(), joint,
                pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, jacobian);
            const matrix_t controlled = jacobian * state_map_;
            const Eigen::Vector3d offset = distance.nearest_points[side] - pin.getData().oMi[joint].translation();
            for (int j = 0; j < state_map_.cols(); ++j) {
                const Eigen::Vector3d angular = controlled.col(j).tail<3>();
                const Eigen::Vector3d velocity = controlled.col(j).head<3>() + angular.cross(offset);
                out.dfdx(i, j) += (side ? 1. : -1.) * normal.dot(velocity);
            }
        }
    }
    return out;
}
}  // namespace zephyr::mpc
