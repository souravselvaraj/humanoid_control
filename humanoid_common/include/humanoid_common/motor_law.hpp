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

// The command whose motor torque (before the clamp) is (1 - a) tau(A) + a tau(B) at EVERY joint state, a in [0, 1] (D-075:
// the handover from the posture stage to the controller). The law is affine in (tau_ff, kp q_des, kp, kd dq_des, kd), so the
// gains and the feedforward are blended and the targets weighted by the gains:
//   kp = (1-a) kpA + a kpB,  kp q_des = (1-a) kpA qA + a kpB qB  (same for kd, dq_des),  tau_ff = (1-a) tauA + a tauB.
// Gains and targets stay within what A and B ask for (convex combinations), and every field changes continuously with a.
// No allocation when `out` already has the joint count.
inline void blendCommands(const MotorCommand& A, const MotorCommand& B, double a, MotorCommand& out) {
  const double w = a < 0.0 ? 0.0 : a > 1.0 ? 1.0 : a, v = 1.0 - w;
  for (Eigen::Index j = 0; j < A.kp.size(); ++j) {
    const double kp = v * A.kp(j) + w * B.kp(j), kd = v * A.kd(j) + w * B.kd(j);
    out.kp(j) = kp;
    out.kd(j) = kd;
    out.q_des(j) = kp > 0.0 ? (v * A.kp(j) * A.q_des(j) + w * B.kp(j) * B.q_des(j)) / kp : v * A.q_des(j) + w * B.q_des(j);  // unused at kp 0
    out.dq_des(j) = kd > 0.0 ? (v * A.kd(j) * A.dq_des(j) + w * B.kd(j) * B.dq_des(j)) / kd : 0.0;
    out.tau_ff(j) = v * A.tau_ff(j) + w * B.tau_ff(j);
  }
}

}  // namespace hc::common
