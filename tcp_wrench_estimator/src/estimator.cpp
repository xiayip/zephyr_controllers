#include "estimator.hpp"

#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace tcp_wrench_estimator {

Estimate solve(const Matrix &jacobian, const Vector &torque) {
  if (!jacobian.allFinite() || !torque.allFinite())
    throw std::invalid_argument("Nonfinite wrench input");

  // J^T [F, M] = tau. Solve in newtons for [F, M / length] so the
  // regularization weights moments and forces on the same physical scale.
  constexpr double length = 0.15; // m
  Matrix a = jacobian.transpose();
  a.rightCols<3>() *= length;
  Eigen::JacobiSVD<Matrix> svd(a, Eigen::ComputeFullU | Eigen::ComputeFullV);
  const auto &sigma = svd.singularValues();
  if (svd.info() != Eigen::Success || !sigma.allFinite())
    throw std::runtime_error("Nonfinite wrench decomposition");

  const double damping = std::clamp(0.06 - sigma[5], 0.01, 0.03);
  const Vector gains =
      sigma.array() / (sigma.array().square() + damping * damping);
  Vector wrench =
      svd.matrixV() * gains.asDiagonal() * svd.matrixU().transpose() * torque;
  wrench.tail<3>() *= length;
  if (!wrench.allFinite())
    throw std::runtime_error("Nonfinite TCP wrench");
  return {wrench, sigma[5] <= damping};
}

std::optional<Estimate>
Estimator::update(int64_t stamp, const Geometry &geometry, const Vector &effort,
                  const std::optional<Vector> &feedforward) {
  if (stamp <= last_ || !effort.allFinite() ||
      (feedforward && !feedforward->allFinite()))
    return std::nullopt;
  const auto dt = stamp - last_;
  // Do not reuse an expired reference or switch baselines for a short gap.
  if (last_ && using_feedforward_ && !feedforward && dt < kResetNs)
    return std::nullopt;

  Vector torque = effort - (feedforward ? *feedforward : geometry.gravity);
  if (last_ && dt <= kResetNs &&
      using_feedforward_ == feedforward.has_value()) {
    const double alpha = -std::expm1(-static_cast<double>(dt) / 50'000'000.0);
    torque = filtered_ + alpha * (torque - filtered_);
  }
  const auto estimate = solve(geometry.jacobian, torque);
  filtered_ = torque;
  last_ = stamp;
  using_feedforward_ = feedforward.has_value();
  return estimate;
}
} // namespace tcp_wrench_estimator
