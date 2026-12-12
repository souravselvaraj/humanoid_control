// Test support: SO(3) exponential/logarithm and right Jacobians (local, right perturbation R Exp(d)).
//   Jr(phi)     = I - (1 - cos t)/t^2 [phi]x + (t - sin t)/t^3 [phi]x^2,        t = |phi|
//   Jr(phi)^-1  = I + 1/2 [phi]x + (1/t^2 - (1 + cos t)/(2 t sin t)) [phi]x^2
// Small-angle branches use Taylor expansions. Used only by the SO(3) test problem; the robot uses
// Pinocchio's Lie-group operations.
#pragma once

#include <Eigen/Geometry>

#include <cmath>

namespace hc::test::so3 {

inline Eigen::Matrix3d hat(const Eigen::Vector3d& w) {
  Eigen::Matrix3d W;
  W << 0, -w(2), w(1), w(2), 0, -w(0), -w(1), w(0), 0;
  return W;
}

inline Eigen::Matrix3d Exp(const Eigen::Vector3d& phi) {
  const double t = phi.norm();
  const Eigen::Matrix3d W = hat(phi);
  if (t < 1e-6) return Eigen::Matrix3d::Identity() + W + 0.5 * W * W;
  return Eigen::Matrix3d::Identity() + (std::sin(t) / t) * W + ((1.0 - std::cos(t)) / (t * t)) * W * W;
}

inline Eigen::Vector3d Log(const Eigen::Matrix3d& R) {
  const Eigen::AngleAxisd aa(R);  // robust near 0 and pi
  return aa.angle() * aa.axis();
}

inline Eigen::Matrix3d Jr(const Eigen::Vector3d& phi) {
  const double t = phi.norm();
  const Eigen::Matrix3d W = hat(phi);
  if (t < 1e-5) return Eigen::Matrix3d::Identity() - 0.5 * W + (1.0 / 6.0) * W * W;
  return Eigen::Matrix3d::Identity() - ((1.0 - std::cos(t)) / (t * t)) * W + ((t - std::sin(t)) / (t * t * t)) * W * W;
}

inline Eigen::Matrix3d JrInv(const Eigen::Vector3d& phi) {
  const double t = phi.norm();
  const Eigen::Matrix3d W = hat(phi);
  if (t < 1e-5) return Eigen::Matrix3d::Identity() + 0.5 * W + (1.0 / 12.0) * W * W;
  return Eigen::Matrix3d::Identity() + 0.5 * W +
         (1.0 / (t * t) - (1.0 + std::cos(t)) / (2.0 * t * std::sin(t))) * W * W;
}

}  // namespace hc::test::so3
