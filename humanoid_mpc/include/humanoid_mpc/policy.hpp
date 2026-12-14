// The MPC policy handed to the WBC: the published plan of one MPC tick, indexed by absolute time.
//   stage k covers [t0 + k dt, t0 + (k+1) dt);  valid for t in [t0, valid_until]  (valid_until <= t0 + N dt)
// With a policy delay of one MPC period the WBC samples offsets [T, 2T), never stage 0 alone; sampling
// outside the validity window is refused (sample() returns false), never extrapolated.
//
// Sampling (consistent with the OCP's explicit Euler discretization, MATHEMATICS §9):
//   q(t)      = interpolate(q_k, q_{k+1}, alpha)            (Pinocchio, on the manifold)
//   v(t)      = difference(q_k, q_{k+1}) / dt               (the stage's velocity; base LOCAL, Pinocchio)
//   hbar(t)   = (1 - alpha) hbar_k + alpha hbar_{k+1}       (h_G / m, [lin; ang], linear within a stage)
//   wrench_i  = u_k (zero-order hold; world axes about the sole reference point, [f; tau])
//   com(t)    = c(q(t));  com_vel = hbar_lin(t);  com_acc = g + sum_i f_i / m   (feed-forward from the wrench)
//   Ldot(t)   = sum_i (p_i - c) x f_i + tau_i  at q(t)       (angular momentum rate about the CoM, world)
#pragma once

#include "humanoid_model/robot_model.hpp"

#include <pinocchio/multibody/data.hpp>

#include <Eigen/Core>

#include <array>
#include <cstdint>
#include <vector>

namespace hc::mpc {

struct MpcPolicy {
  std::uint64_t seq = 0;
  bool valid = false;
  double t0 = 0.0, dt = 0.02, valid_until = -1.0;
  int N = 0;
  std::vector<Eigen::VectorXd> xs;                // N + 1 states (storage, 36)
  std::vector<Eigen::VectorXd> us;                // N inputs (35)
  std::vector<std::array<bool, 2>> stance;        // N + 1 contact modes [left, right]
  void allocate(int horizon, int nxq, int nu);
  bool covers(double t) const { return valid && t >= t0 - 1e-9 && t <= valid_until + 1e-9; }
};

struct PolicySample {
  Eigen::VectorXd q, v;                           // nq = 30, nv = 29
  Eigen::Matrix<double, 6, 1> hbar = Eigen::Matrix<double, 6, 1>::Zero();
  std::array<Eigen::Matrix<double, 6, 1>, 2> wrench{};
  std::array<bool, 2> stance{{true, true}};
  Eigen::Vector3d com = Eigen::Vector3d::Zero(), com_vel = Eigen::Vector3d::Zero(), com_acc = Eigen::Vector3d::Zero();
  Eigen::Vector3d ang_momentum_rate = Eigen::Vector3d::Zero();
  int stage = 0;
  double alpha = 0.0;
};

// Arrival class of an MPC output at the control thread (D-053). Controller time throughout (the clock the policy is
// sampled on). A certified plan computed from the state at t0 is due at t0 + delay:
//   OnTime   - received by t0 + delay: activated at t0 + delay;
//   Late     - received later, by t0 + delay + max_lateness: activated on receipt (counted; its age at activation is
//              delay + lateness, bounded by delay + max_lateness, which must lie within the validated policy delays);
//   Expired  - received after that: discarded, never activated (the previous policy, or the recovery, stays in force);
//   Rejected - not certified (solver status or gate).
// Dropped requests (never solved) and budget-refused adaptive iterations are counted separately.
enum class PolicyArrival { OnTime, Late, Expired, Rejected };
const char* toString(PolicyArrival a);
PolicyArrival classifyArrival(bool published, double t0, double t_receipt, double delay, double max_lateness);

// Samples policies without heap allocation (owns its pinocchio::Data and buffers; one per thread).
class PolicySampler {
 public:
  explicit PolicySampler(const model::RobotModel& robot);
  // false (out unchanged) if t is outside [t0, valid_until] or the policy is invalid.
  bool sample(const MpcPolicy& p, double t, PolicySample& out);
  void allocate(PolicySample& out) const;

 private:
  const model::RobotModel& robot_;
  pinocchio::Data data_;
  double mass_;
};

}  // namespace hc::mpc
