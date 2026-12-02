#pragma once
#include <array>
#include <cmath>
#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace arm_kinematics {
using Joints = Eigen::Matrix<double, 6, 1>;
constexpr double pi = 3.14159265358979323846;
inline const std::array<std::array<double, 4>, 6> dh_params{{
    {0, 0, 0.333, 0}, {0, -pi / 2, 0, 0}, {0, pi / 2, 0.316, 0},
    {0.0825, pi / 2, 0, 0}, {-0.0825, -pi / 2, 0.384, 0}, {0, pi / 2, 0, 0}}};

inline Eigen::Matrix4d dh_transform(double a, double alpha, double d, double theta) {
  const double ct = std::cos(theta), st = std::sin(theta);
  const double ca = std::cos(alpha), sa = std::sin(alpha);
  Eigen::Matrix4d transform;
  transform << ct, -st * ca, st * sa, a * ct,
               st, ct * ca, -ct * sa, a * st,
               0, sa, ca, d,
               0, 0, 0, 1;
  return transform;
}

inline Eigen::Matrix4d forward_kinematics(const Joints &theta) {
  Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
  for (int i = 0; i < 6; ++i) {
    const auto &p = dh_params[i];
    pose = (pose * dh_transform(p[0], p[1], p[2], theta[i] + p[3])).eval();
  }
  return pose;
}

inline Eigen::Vector3d rotation_vector(const Eigen::Matrix3d &rotation) {
  return 0.5 * Eigen::Vector3d(rotation(2, 1) - rotation(1, 2),
                             rotation(0, 2) - rotation(2, 0),
                             rotation(1, 0) - rotation(0, 1));
}

inline Eigen::Matrix<double, 6, 6> compute_jacobian(const Joints &theta, double eps = 1e-6) {
  const auto pose = forward_kinematics(theta);
  Eigen::Matrix<double, 6, 6> jacobian;
  for (int i = 0; i < 6; ++i) {
    Joints next = theta;
    next[i] += eps;
    const auto changed = forward_kinematics(next);
    jacobian.block<3, 1>(0, i) = (changed.block<3, 1>(0, 3) - pose.block<3, 1>(0, 3)) / eps;
    jacobian.block<3, 1>(3, i) = rotation_vector(
        changed.block<3, 3>(0, 0) * pose.block<3, 3>(0, 0).transpose()) / eps;
  }
  return jacobian;
}

struct IKResult {
  Joints angles;
  double error;
  bool converged;
};

inline IKResult numerical_ik(const Eigen::Matrix4d &target, Joints theta,
                             int max_iter = 100, double tol = 1e-4) {
  Joints error = Joints::Zero();
  for (int iteration = 0; iteration < max_iter; ++iteration) {
    const auto current = forward_kinematics(theta);
    error.head<3>() = target.block<3, 1>(0, 3) - current.block<3, 1>(0, 3);
    const Eigen::AngleAxisd orientation_error(
        target.block<3, 3>(0, 0) * current.block<3, 3>(0, 0).transpose());
    error.tail<3>() = orientation_error.angle() * orientation_error.axis();
    if (error.norm() < tol) return {theta, error.norm(), true};
    const auto jacobian = compute_jacobian(theta);
    Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>> svd(jacobian, Eigen::ComputeFullU | Eigen::ComputeFullV);
    // The first two DH axes coincide; reject finite-difference noise in that direction.
    svd.setThreshold(1e-6);
    theta += svd.solve(error);
    theta = theta.cwiseMax(-2 * pi).cwiseMin(2 * pi);
  }
  return {theta, error.norm(), false};
}
}  // namespace arm_kinematics
