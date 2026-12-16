// Distribution of a total force and moment over the stance feet (exp/mpc-wbc-consistency, D-069).
//
// The WBC's contact-wrench task asks for the planned wrenches. Its CoM and orientation tasks ask, through their feedback, for a
// different total force and moment whenever the robot is off the plan: the two contradict each other, so a strong wrench task
// weakens the rejection of disturbances. Adding to the planned wrenches exactly what the feedback asks for removes the
// contradiction; what the wrench task then still decides is what the plan alone knows: the distribution between the feet.
#pragma once

#include <Eigen/Cholesky>
#include <Eigen/Core>

#include <array>

namespace hc::controllers {

using Wrench = Eigen::Matrix<double, 6, 1>;  // [f; tau], world axes, about the foot's sole reference point

// The smallest wrenches d_i, in the norm sum_i (|f_i|^2 + |tau_i|^2 / lever^2) / share_i, with
//   sum_i f_i = force,   sum_i (p_i - c) x f_i + tau_i = moment  (about the CoM c).
// share_i >= 0: the feet's shares (0: the foot gets nothing), e.g. of the planned vertical force. False (d unchanged) if no
// foot has a share. No allocation.
inline bool distributeWrench(const Eigen::Vector3d& force, const Eigen::Vector3d& moment, const Eigen::Vector3d& c, const std::array<Eigen::Vector3d, 2>& p,
                             const std::array<double, 2>& share, double lever, std::array<Wrench, 2>& d) {
  Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
  std::array<Eigen::Matrix<double, 6, 6>, 2> G;
  Wrench w;
  w << 1.0, 1.0, 1.0, lever * lever, lever * lever, lever * lever;
  double total = 0.0;
  for (std::size_t i = 0; i < 2; ++i) {
    const Eigen::Vector3d r = p[i] - c;
    G[i].setIdentity();
    G[i].block<3, 3>(3, 0) << 0.0, -r.z(), r.y(), r.z(), 0.0, -r.x(), -r.y(), r.x(), 0.0;
    if (share[i] <= 0.0) continue;
    total += share[i];
    H.noalias() += share[i] * G[i] * w.asDiagonal() * G[i].transpose();
  }
  if (!(total > 0.0)) return false;
  Wrench demand;
  demand << force, moment;
  const Wrench y = H.ldlt().solve(demand);  // H is positive definite with one loaded foot already
  for (std::size_t i = 0; i < 2; ++i) d[i] = share[i] > 0.0 ? Wrench(share[i] * w.asDiagonal() * G[i].transpose() * y) : Wrench(Wrench::Zero());
  return true;
}

}  // namespace hc::controllers
