#include "cartesian_reference/RelativeEstimator.h"
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <cmath>
#include <stdexcept>

namespace zephyr::reference {
namespace {
Eigen::Matrix3d skew(const Vec3 &v) {
  Eigen::Matrix3d m;
  m << 0., -v.z(), v.y(), v.z(), 0., -v.x(), -v.y(), v.x(), 0.;
  return m;
}
Eigen::Quaterniond rotation(const Vec3 &v) {
  return v.norm() < 1e-12 ? Eigen::Quaterniond::Identity()
                        : Eigen::Quaterniond(Eigen::AngleAxisd(v.norm(), v.normalized()));
}
bool positive_covariance(const Covariance &p) {
  return p.allFinite() && (p - p.transpose()).norm() < 1e-8 &&
         Eigen::LLT<Covariance>(p).info() == Eigen::Success;
}
} // namespace
Pose compose(const Pose &a, const Pose &b) { return {a.p + a.q * b.p, a.q * b.q}; }
Pose inverse(const Pose &p) { return {-(p.q.conjugate() * p.p), p.q.conjugate()}; }
Covariance rotate_covariance(const Covariance &p, const Eigen::Quaterniond &q) {
  Covariance a = Covariance::Zero();
  a.topLeftCorner<3, 3>() = a.bottomRightCorner<3, 3>() = q.toRotationMatrix();
  return a * p * a.transpose();
}
double RelativeEstimate::position_std() const {
  return std::sqrt(std::max(0., Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(
      covariance.topLeftCorner<3, 3>()).eigenvalues().maxCoeff()));
}
RelativeEstimate with_locked_orientation(const Pose &z, const Covariance &p,
    const Eigen::Quaterniond &locked, const Vec3 &offset) {
  const Vec3 observed_offset = z.q * offset;
  Covariance jacobian = Covariance::Identity();
  jacobian.topRightCorner<3, 3>() = skew(observed_offset);
  return {{z.p - observed_offset + locked * offset, locked},
          jacobian * p * jacobian.transpose()};
}
void EstimatorSettings::validate() const {
  for (double v : {translation_noise, rotation_noise, translation_per_m,
                   rotation_per_rad, position_floor, rotation_floor,
                   innovation_limit, position_innovation_limit,
                   max_position_std, max_rotation_std,
                   max_prediction_age, max_update_gap,
                   max_prediction_translation, max_prediction_rotation})
    if (!std::isfinite(v) || v <= 0.)
      throw std::invalid_argument("relative estimator settings must be positive");
  if (position_floor >= max_position_std || rotation_floor >= max_rotation_std)
    throw std::invalid_argument("estimator floors must be below confidence bounds");
  if (max_update_gap < max_prediction_age)
    throw std::invalid_argument("update gap must cover prediction window");
  if (!observation_target_offset.allFinite())
    throw std::invalid_argument("observation target offset must be finite");
}
RelativeEstimator::RelativeEstimator(const EstimatorSettings &s) : settings_(s) {
  s.validate();
}
void RelativeEstimator::reset() {
  estimate_.reset();
  locked_orientation_.reset();
  last_input_stamp_ = -1.;
  accepted = rejected = 0;
  innovation_squared = 0.;
  status = "uninitialized";
}
void RelativeEstimator::lock_orientation(const Eigen::Quaterniond &orientation) {
  if (!estimate_) throw std::logic_error("acquire before locking orientation");
  const Pose validated(Vec3::Zero(), orientation);
  locked_orientation_ = validated.q;
  auto adjusted = with_locked_orientation(estimate_->pose, estimate_->covariance,
      tcp_.q.conjugate() * *locked_orientation_, settings_.observation_target_offset);
  estimate_->pose = adjusted.pose;
  estimate_->covariance = adjusted.covariance;
  // Position observations must not correct or gain false information from a
  // commanded orientation. Its uncertainty is not a measurement of the scene.
  estimate_->covariance.topRightCorner<3, 3>().setZero();
  estimate_->covariance.bottomLeftCorner<3, 3>().setZero();
  floor(estimate_->covariance);
}
void RelativeEstimator::floor(Covariance &p) const {
  p = .5 * (p + p.transpose()).eval();
  for (int i = 0; i < 6; ++i) {
    const double f = i < 3 ? settings_.position_floor : settings_.rotation_floor;
    p(i, i) = std::max(p(i, i), f * f);
  }
}
bool RelativeEstimator::usable(const Covariance &p) const {
  if (!positive_covariance(p)) return false;
  return Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(p.topLeftCorner<3, 3>()).eigenvalues().maxCoeff() <=
             std::pow(settings_.max_position_std, 2) &&
         (position_only() ||
          Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(p.bottomRightCorner<3, 3>()).eigenvalues().maxCoeff() <=
             std::pow(settings_.max_rotation_std, 2));
}
RelativeEstimate RelativeEstimator::transport(const Pose &tcp, double stamp) const {
  const Pose delta = compose(inverse(tcp), tcp_);
  RelativeEstimate out{compose(delta, estimate_->pose),
                       rotate_covariance(estimate_->covariance, delta.q), stamp_};
  if (locked_orientation_) out.pose.q = tcp.q.conjugate() * *locked_orientation_;
  const double dt = stamp - stamp_;
  const double dp = (tcp.p - tcp_.p).norm();
  const double dr = tcp.q.angularDistance(tcp_.q);
  Covariance noise = Covariance::Zero();
  noise.topLeftCorner<3, 3>().diagonal().setConstant(
      std::pow(settings_.translation_noise, 2) * dt +
      std::pow(settings_.translation_per_m * dp, 2));
  noise.bottomRightCorner<3, 3>().diagonal().setConstant(
      std::pow(settings_.rotation_noise, 2) * dt +
      std::pow(settings_.rotation_per_rad * dr, 2));
  Covariance jacobian = Covariance::Identity();
  jacobian.topRightCorner<3, 3>() = -skew(delta.q * estimate_->pose.p);
  out.covariance += jacobian * noise * jacobian.transpose();
  floor(out.covariance);
  return out;
}
std::optional<RelativeEstimate> RelativeEstimator::predict(const Pose &tcp, double stamp) const {
  if (!estimate_ || !std::isfinite(stamp) || stamp < stamp_ ||
      stamp - stamp_ > settings_.max_prediction_age ||
      (tcp.p - tcp_.p).norm() > settings_.max_prediction_translation ||
      tcp.q.angularDistance(tcp_.q) > settings_.max_prediction_rotation) return {};
  auto prediction = transport(tcp, stamp);
  if (!usable(prediction.covariance)) return {};
  return prediction;
}
bool RelativeEstimator::update(const Pose &z, const Covariance &input,
                               const Pose &tcp, double stamp) {
  auto reject = [this](const char *why) { ++rejected; status = why; return false; };
  if (!std::isfinite(stamp) || stamp < 0 || stamp <= last_input_stamp_)
    return reject("nonmonotonic_stamp");
  last_input_stamp_ = stamp;
  innovation_squared = 0.;
  if (!positive_covariance(input)) return reject("invalid_covariance");
  Covariance measurement = input;
  Pose observation = z;
  if (locked_orientation_) {
    const auto adjusted = with_locked_orientation(z, input,
        tcp.q.conjugate() * *locked_orientation_, settings_.observation_target_offset);
    observation = adjusted.pose;
    measurement = adjusted.covariance;
  }
  floor(measurement);
  if (!usable(measurement)) return reject("uncertain_measurement");
  if (!estimate_) {
    estimate_ = RelativeEstimate{observation, measurement, stamp};
  } else {
    if (stamp - stamp_ > settings_.max_update_gap)
      return reject("prediction_expired_reset_required");
    auto prediction = transport(tcp, stamp);
    const Twist residual = observation.error(prediction.pose);
    if (position_only()) {
      const Eigen::Matrix3d p = prediction.covariance.topLeftCorner<3, 3>();
      const Eigen::Matrix3d r = measurement.topLeftCorner<3, 3>();
      const Eigen::Matrix3d sum = p + r;
      const Eigen::LDLT<Eigen::Matrix3d> solve(sum);
      const Vec3 error = residual.head<3>();
      innovation_squared = error.dot(solve.solve(error));
      if (!std::isfinite(innovation_squared) ||
          innovation_squared > settings_.position_innovation_limit)
        return reject("position_innovation_rejected");
      const Eigen::Matrix3d gain = solve.solve(p.transpose()).transpose();
      prediction.pose.p += gain * error;
      const Eigen::Matrix3d remaining = Eigen::Matrix3d::Identity() - gain;
      prediction.covariance.topLeftCorner<3, 3>() =
          remaining * p * remaining.transpose() + gain * r * gain.transpose();
      prediction.covariance.topRightCorner<3, 3>().setZero();
      prediction.covariance.bottomLeftCorner<3, 3>().setZero();
      floor(prediction.covariance);
      if (!usable(prediction.covariance)) return reject("uncertain_estimate");
      estimate_ = prediction;
    } else {
      const Covariance sum = prediction.covariance + measurement;
      Eigen::LDLT<Covariance> solve(sum);
      innovation_squared = residual.dot(solve.solve(residual));
      if (!std::isfinite(innovation_squared) || innovation_squared > settings_.innovation_limit)
        return reject("innovation_rejected");
      const Covariance gain = solve.solve(prediction.covariance.transpose()).transpose();
      const Twist correction = gain * residual;
      RelativeEstimate updated;
      updated.pose = {prediction.pose.p + correction.head<3>(),
                      rotation(correction.tail<3>()) * prediction.pose.q};
      const Covariance remaining = Covariance::Identity() - gain;
      // Joseph form and the first-order error-state reset preserve covariance.
      updated.covariance = remaining * prediction.covariance * remaining.transpose() +
                           gain * measurement * gain.transpose();
      Covariance reset = Covariance::Identity();
      const Vec3 angle = correction.tail<3>();
      const auto cross = skew(angle);
      const double theta = angle.norm();
      if (theta > 1e-6)
        reset.bottomRightCorner<3, 3>() +=
            (1. - std::cos(theta)) / (theta * theta) * cross +
            (theta - std::sin(theta)) / (theta * theta * theta) * cross * cross;
      else
        reset.bottomRightCorner<3, 3>() += .5 * cross;
      updated.covariance = reset * updated.covariance * reset.transpose();
      floor(updated.covariance);
      if (!usable(updated.covariance)) return reject("uncertain_estimate");
      estimate_ = updated;
    }
  }
  tcp_ = tcp;
  stamp_ = stamp;
  estimate_->observation_stamp = stamp;
  ++accepted;
  status = position_only() ? "position_accepted_orientation_locked" : "accepted";
  return true;
}
} // namespace zephyr::reference
