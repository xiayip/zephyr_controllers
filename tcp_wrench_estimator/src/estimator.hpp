#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace tcp_wrench_estimator {
using Vector = Eigen::Matrix<double, 6, 1>;
using Matrix = Eigen::Matrix<double, 6, 6>;
constexpr char kTcp[] = "omni_picker_tcp";
constexpr char kFlange[] = "zephyr_arm_flange_link";
constexpr int64_t kResetNs = 100'000'000;

struct Geometry {
  Matrix jacobian;
  Vector gravity;
};

class ArmModel {
public:
  ArmModel(const std::string &description,
           const std::vector<std::string> &joints,
           const std::vector<double> &gravity, const std::vector<double> &scale,
           const std::vector<double> &bias);
  ~ArmModel();
  Geometry evaluate(const Vector &position);
  Vector flangeWrench(const Vector &tcp_wrench) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

struct Estimate {
  Vector wrench;
  bool near_singular;
};

Estimate solve(const Matrix &jacobian, const Vector &torque);

class Estimator {
public:
  std::optional<Estimate> update(int64_t stamp, const Geometry &geometry,
                                 const Vector &effort,
                                 const std::optional<Vector> &feedforward);
  void reset() { last_ = 0; }

private:
  int64_t last_{0};
  bool using_feedforward_{false};
  Vector filtered_{Vector::Zero()};
};
} // namespace tcp_wrench_estimator
