#include "estimator.hpp"

#include <algorithm>
#include <array>
#include <stdexcept>
#include <unordered_set>

#include "pinocchio/algorithm/frames.hpp"
#include "pinocchio/algorithm/jacobian.hpp"
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/parsers/urdf.hpp"

namespace tcp_wrench_estimator {
namespace pin = pinocchio;

struct ArmModel::Impl {
  pin::Model model;
  std::unique_ptr<pin::Data> data;
  pin::FrameIndex tcp;
  Matrix flange_from_tcp;
  Eigen::VectorXd q;
  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian;
  std::array<int, 6> iq, iv;
  Vector scale, bias;
};

ArmModel::ArmModel(const std::string &description,
                   const std::vector<std::string> &joints,
                   const std::vector<double> &gravity,
                   const std::vector<double> &scale,
                   const std::vector<double> &bias)
    : impl_(std::make_unique<Impl>()) {
  if (joints.size() != 6 || gravity.size() != 3 || scale.size() != 6 ||
      bias.size() != 6 ||
      std::unordered_set<std::string>(joints.begin(), joints.end()).size() != 6)
    throw std::invalid_argument(
        "Expected six unique joints and matching gravity calibration");

  auto &p = *impl_;
  pin::urdf::buildModelFromXML(description, p.model);
  if (!p.model.existFrame(kTcp))
    throw std::invalid_argument("TCP frame not found: " + std::string(kTcp));
  p.tcp = p.model.getFrameId(kTcp);
  if (!p.model.existFrame(kFlange))
    throw std::invalid_argument("Flange frame not found: " +
                                std::string(kFlange));
  const auto &tcp = p.model.frames[p.tcp];
  const auto &flange = p.model.frames[p.model.getFrameId(kFlange)];
  if (flange.parentJoint != tcp.parentJoint)
    throw std::invalid_argument("Flange and TCP must be rigidly connected");
  // Pinocchio stores both placements relative to the same moving joint.
  // Wrenches transform as [R F, R M + p x (R F)].
  p.flange_from_tcp =
      (flange.placement.inverse() * tcp.placement).toDualActionMatrix();
  p.model.gravity.setZero();
  p.model.gravity.linear() = Eigen::Map<const Eigen::Vector3d>(gravity.data());
  p.scale = Eigen::Map<const Vector>(scale.data());
  p.bias = Eigen::Map<const Vector>(bias.data());
  if (!p.model.gravity.linear().allFinite() || !p.scale.allFinite() ||
      !p.bias.allFinite())
    throw std::invalid_argument("Nonfinite gravity calibration");

  const auto &chain = p.model.supports[tcp.parentJoint];
  // Use the position adapter's joint order for both the calibration and J.
  for (std::size_t i = 0; i < joints.size(); ++i) {
    if (!p.model.existJointName(joints[i]))
      throw std::invalid_argument("Missing arm joint: " + joints[i]);
    const auto id = p.model.getJointId(joints[i]);
    if (std::find(chain.begin(), chain.end(), id) == chain.end())
      throw std::invalid_argument("Joint outside TCP chain: " + joints[i]);
    const auto &joint = p.model.joints[id];
    if (joint.nq() != 1 || joint.nv() != 1)
      throw std::invalid_argument("Expected a one-axis joint: " + joints[i]);
    p.iq[i] = joint.idx_q();
    p.iv[i] = joint.idx_v();
  }
  // As in gravity_compensation_model, leave all other joints at neutral.
  p.q = pin::neutral(p.model);
  p.jacobian.resize(6, p.model.nv);
  p.data = std::make_unique<pin::Data>(p.model);
}

ArmModel::~ArmModel() = default;

Geometry ArmModel::evaluate(const Vector &position) {
  auto &p = *impl_;
  for (int i = 0; i < 6; ++i)
    p.q[p.iq[i]] = position[i];

  const auto &g = pin::computeGeneralizedGravity(p.model, *p.data, p.q);
  pin::computeJointJacobians(p.model, *p.data, p.q);
  p.jacobian.setZero();
  // LOCAL keeps both the reference point and the axes at the TCP.
  pin::getFrameJacobian(p.model, *p.data, p.tcp, pin::LOCAL, p.jacobian);
  Geometry result;
  for (int i = 0; i < 6; ++i) {
    result.jacobian.col(i) = p.jacobian.col(p.iv[i]);
    result.gravity[i] = p.scale[i] * g[p.iv[i]] + p.bias[i];
  }
  return result;
}

Vector ArmModel::flangeWrench(const Vector &tcp_wrench) const {
  return impl_->flange_from_tcp * tcp_wrench;
}
} // namespace tcp_wrench_estimator
