#include "cartesian_reference/Pose.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace zephyr::reference {
Pose::Pose(const Vec3 &position, const Eigen::Quaterniond &orientation)
    : p(position), q(orientation) {
  if (!p.allFinite() || !q.coeffs().allFinite() ||
      std::abs(q.norm() - 1.) > .01) {
    throw std::invalid_argument("pose needs finite xyz and a unit quaternion");
  }
  q.normalize();
}
Pose Pose::offset(const Vec3 &delta, bool tool) const {
  return Pose(p + (tool ? q * delta : delta), q);
}
Twist Pose::error(const Pose &actual) const {
  Eigen::Quaterniond rotation = q * actual.q.conjugate();
  if (rotation.w() < 0.) {
    rotation.coeffs() *= -1.;
  }
  const double norm = rotation.vec().norm();
  Twist result = Twist::Zero();
  result.head<3>() = p - actual.p;
  if (norm > 1e-10) {
    result.tail<3>() =
        rotation.vec() *
        (2. * std::atan2(norm, std::max(rotation.w(), 0.)) / norm);
  }
  return result;
}
}
