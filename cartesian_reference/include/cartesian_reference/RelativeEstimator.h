#pragma once
#include <optional>
#include <string>
#include "cartesian_reference/Pose.h"

namespace zephyr::reference {
using Covariance = Eigen::Matrix<double, 6, 6>;
struct RelativeEstimate {
  Pose pose; // current TCP <- desired TCP
  Covariance covariance;
  double observation_stamp{};
  double position_std() const;
};
struct EstimatorSettings {
  double translation_noise{.002}; // m / sqrt(s), including unmodelled motion
  double rotation_noise{.02};     // rad / sqrt(s)
  double translation_per_m{.03};
  double rotation_per_rad{.05};
  double position_floor{.0005};
  double rotation_floor{.005};
  double innovation_limit{22.46}; // squared Mahalanobis distance, 6 dimensions
  double position_innovation_limit{16.27}; // 3 dimensions, approximately 99.9%
  double max_position_std{.01};
  double max_rotation_std{.25};
  double max_prediction_age{.15};
  double max_update_gap{.5}; // consistent measurements may recover a brief gap
  double max_prediction_translation{.03}; // TCP displacement since accepted image
  double max_prediction_rotation{.25};    // rad, since accepted image
  Vec3 observation_target_offset{Vec3::Zero()}; // landmark -> TCP, in observed goal axes
  void validate() const;
};

// Error-state pose filter. Corrections are [translation, left rotation] in TCP
// axes, not Euler angles. Absolute FK is used only to predict relative motion;
// each observation supplies an independently measured camera-relative goal.
// It does not calibrate robot zeros or claim to remove a fixed camera/TCP bias.
class RelativeEstimator {
public:
  explicit RelativeEstimator(const EstimatorSettings & = {});
  void reset();
  // After full-pose acquisition, use only position observations and hold this
  // commanded orientation in base. Reset restores full-pose acquisition.
  void lock_orientation(const Eigen::Quaterniond &base_orientation);
  bool position_only() const { return locked_orientation_.has_value(); }
  bool update(const Pose &measurement, const Covariance &, const Pose &tcp,
              double stamp);
  std::optional<RelativeEstimate> predict(const Pose &tcp, double stamp) const;
  bool initialized() const { return estimate_.has_value(); }
  double innovation_squared{};
  std::string status{"uninitialized"};
  unsigned accepted{}, rejected{};
private:
  EstimatorSettings settings_;
  std::optional<RelativeEstimate> estimate_;
  Pose tcp_;
  std::optional<Eigen::Quaterniond> locked_orientation_;
  double stamp_{}, last_input_stamp_{-1.};
  RelativeEstimate transport(const Pose &, double) const;
  bool usable(const Covariance &) const;
  void floor(Covariance &) const;
};
Pose compose(const Pose &, const Pose &);
Pose inverse(const Pose &);
Covariance rotate_covariance(const Covariance &, const Eigen::Quaterniond &);
// Undo an observation's rotating landmark->TCP offset, then reapply it using
// the locked direction. Also propagate the original xyz/rotation cross terms.
RelativeEstimate with_locked_orientation(const Pose &, const Covariance &,
                                        const Eigen::Quaterniond &, const Vec3 &);
} // namespace zephyr::reference
