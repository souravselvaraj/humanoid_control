#include "humanoid_mpc/policy.hpp"

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>

#include <algorithm>
#include <cmath>

namespace hc::mpc {

const char* toString(PolicyArrival a) {
  switch (a) {
    case PolicyArrival::OnTime: return "on_time";
    case PolicyArrival::Late: return "late";
    case PolicyArrival::Expired: return "expired";
    case PolicyArrival::Rejected: return "rejected";
  }
  return "unknown";
}

PolicyArrival classifyArrival(bool published, double t0, double t_receipt, double delay, double max_lateness) {
  if (!published) return PolicyArrival::Rejected;
  const double due = t0 + delay;
  if (t_receipt <= due + 1e-9) return PolicyArrival::OnTime;
  if (t_receipt <= due + max_lateness + 1e-9) return PolicyArrival::Late;
  return PolicyArrival::Expired;
}

void MpcPolicy::allocate(int horizon, int nxq, int nu) {
  N = horizon;
  xs.assign(static_cast<std::size_t>(N + 1), Eigen::VectorXd::Zero(nxq));
  us.assign(static_cast<std::size_t>(N), Eigen::VectorXd::Zero(nu));
  stance.assign(static_cast<std::size_t>(N + 1), {true, true});
  valid = false;
}

PolicySampler::PolicySampler(const model::RobotModel& robot) : robot_(robot), data_(robot.model()), mass_(robot.mass()) {}

void PolicySampler::allocate(PolicySample& out) const {
  out.q.setZero(robot_.model().nq);
  out.v.setZero(robot_.model().nv);
}

bool PolicySampler::sample(const MpcPolicy& p, double t, PolicySample& out) {
  if (!p.covers(t) || p.N < 1) return false;
  const auto& m = robot_.model();
  const double s = (t - p.t0) / p.dt;
  const int k = std::clamp(static_cast<int>(std::floor(s)), 0, p.N - 1);
  const double alpha = std::clamp(s - k, 0.0, 1.0);
  const Eigen::VectorXd& xk = p.xs[static_cast<std::size_t>(k)];
  const Eigen::VectorXd& xk1 = p.xs[static_cast<std::size_t>(k + 1)];
  const Eigen::VectorXd& uk = p.us[static_cast<std::size_t>(k)];
  // State storage: (hbar 6, q 30) (CentroidalOcp layout).
  pinocchio::interpolate(m, xk.tail(m.nq), xk1.tail(m.nq), alpha, out.q);
  pinocchio::difference(m, xk.tail(m.nq), xk1.tail(m.nq), out.v);
  out.v /= p.dt;
  out.hbar = (1.0 - alpha) * xk.head<6>() + alpha * xk1.head<6>();
  out.stance = p.stance[static_cast<std::size_t>(k)];
  for (int i = 0; i < 2; ++i) out.wrench[static_cast<std::size_t>(i)] = uk.segment<6>(6 * i);
  out.stage = k;
  out.alpha = alpha;
  out.com = pinocchio::centerOfMass(m, data_, out.q);  // also computes the joint placements
  pinocchio::updateFramePlacements(m, data_);
  out.com_vel = out.hbar.head<3>();
  out.com_acc = Eigen::Vector3d(0.0, 0.0, -9.81);
  out.ang_momentum_rate.setZero();
  for (int i = 0; i < 2; ++i) {
    const Eigen::Vector3d f = uk.segment<3>(6 * i), tq = uk.segment<3>(6 * i + 3);
    const Eigen::Vector3d pi = data_.oMf[robot_.soleFrame(static_cast<model::Side>(i))].translation();
    out.com_acc += f / mass_;
    out.ang_momentum_rate += (pi - out.com).cross(f) + tq;
  }
  return true;
}

}  // namespace hc::mpc
