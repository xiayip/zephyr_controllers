#pragma once
#include <Eigen/Geometry>
namespace zephyr::reference {
using Vec3 = Eigen::Vector3d;
using Twist = Eigen::Matrix<double, 6, 1>;
struct Pose {
  Vec3 p{Vec3::Zero()};
  Eigen::Quaterniond q{Eigen::Quaterniond::Identity()};
  Pose() = default;
  Pose(const Vec3 &, const Eigen::Quaterniond &);
  Pose offset(const Vec3 &, bool tool = false) const;
  Twist error(const Pose &) const;
};
}
