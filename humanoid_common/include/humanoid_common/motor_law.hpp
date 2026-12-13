// The motor law of MotorCommand (shared by simulated motors and, later, the safety layer's prediction):
//   tau = clamp(tau_ff + kp (q_des - q) + kd (dq_des - dq), -effort, effort).
// In place: no allocation when `tau` already has the joint count.
#pragma once

#include "humanoid_common/types.hpp"

namespace hc::common {

inline void motorTorque(const MotorCommand& c, const Eigen::VectorXd& q, const Eigen::VectorXd& dq, const Eigen::VectorXd& effort,
                        Eigen::VectorXd& tau) {
  tau = c.tau_ff;
  tau.array() += c.kp.array() * (c.q_des - q).array() + c.kd.array() * (c.dq_des - dq).array();
  tau = tau.cwiseMax(-effort).cwiseMin(effort);
}

}  // namespace hc::common
