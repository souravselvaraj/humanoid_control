#include "humanoid_mpc/plan_dynamics.hpp"

#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace hc::mpc {

PlanDynamics::PlanDynamics(const model::RobotModel& robot, int horizon) : robot_(robot), data_(robot.model()) {
  const auto& m = robot.model();
  const auto n = static_cast<std::size_t>(horizon);
  v_.assign(n, Eigen::VectorXd::Zero(m.nv));
  tau_.assign(n, Eigen::VectorXd::Zero(model::RobotModel::kNj));
  acc_.assign(n, Eigen::VectorXd::Zero(m.nv));
  q_ = qk_ = Eigen::VectorXd::Zero(m.nq);
  a_ = dv_ = f_ = Eigen::VectorXd::Zero(m.nv);
  J_ = Eigen::MatrixXd::Zero(6, m.nv);
  out_.ratio.assign(n, 0.0);
  out_.joint.assign(n, -1);
  out_.base_residual.assign(n, 0.0);
}

const PlanTorques& PlanDynamics::evaluate(const std::vector<Eigen::VectorXd>& xs, const std::vector<Eigen::VectorXd>& us, double dt) {
  const auto& m = robot_.model();
  const int N = static_cast<int>(us.size()), nj = model::RobotModel::kNj;
  if (N > static_cast<int>(v_.size()) || static_cast<int>(xs.size()) < N + 1 || N < 2) throw std::invalid_argument("PlanDynamics: plan size");
  const double mass = robot_.mass();
  // Stage velocities: A_b v_b = m hbar - A_j v_j (as in the OCP's dynamics).
  for (int k = 0; k < N; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    qk_ = xs[ks].tail(m.nq);
    pinocchio::computeCentroidalMap(m, data_, qk_);
    lu_.compute(data_.Ag.leftCols<6>());
    Eigen::Matrix<double, 6, 1> rhs = mass * xs[ks].head<6>();
    rhs.noalias() -= data_.Ag.rightCols(nj) * us[ks].tail(nj);
    v_[ks].head<6>() = lu_.solve(rhs);
    v_[ks].tail(nj) = us[ks].tail(nj);
  }
  out_.stages = N - 1;
  out_.max_ratio = out_.max_base_residual = 0.0;
  out_.max_stage = out_.max_joint = -1;
  const Eigen::VectorXd& effort = robot_.limits().effort;
  for (int k = 0; k + 1 < N; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    // Stage inputs act over [t_k, t_k + dt): evaluate at its midpoint; the acceleration is the central difference of the
    // stage velocities around it (one-sided at stage 0).
    qk_ = xs[ks].tail(m.nq);
    dv_ = (0.5 * dt) * v_[ks];
    pinocchio::integrate(m, qk_, dv_, q_);
    a_ = v_[ks + 1];
    if (k > 0) {
      a_ -= v_[ks - 1];
      a_ /= 2.0 * dt;
    } else {
      a_ -= v_[ks];
      a_ /= dt;
    }
    if (!joint_acceleration) a_.tail(nj).setZero();
    const bool balanced = base_acceleration == BaseAcceleration::Balanced;
    if (balanced) a_.head<6>().setZero();
    f_ = pinocchio::rnea(m, data_, q_, v_[ks], a_);  // includes model.armature
    pinocchio::computeJointJacobians(m, data_, q_);
    pinocchio::updateFramePlacements(m, data_);
    for (int i = 0; i < 2; ++i) {
      J_.setZero();
      pinocchio::getFrameJacobian(m, data_, robot_.soleFrame(static_cast<model::Side>(i)), pinocchio::LOCAL_WORLD_ALIGNED, J_);
      f_.noalias() -= J_.transpose() * us[ks].segment<6>(6 * i);
    }
    if (balanced) {  // f is affine in a: choose a_b so that its unactuated rows vanish
      pinocchio::crba(m, data_, q_);  // upper triangle: rows 0..5 hold M_bb and M_bj
      const Eigen::Matrix<double, 6, 6> Mbb = data_.M.topLeftCorner<6, 6>().selfadjointView<Eigen::Upper>();
      const Eigen::Matrix<double, 6, 1> ab = Mbb.llt().solve(-f_.head<6>());
      f_.head<6>().noalias() += Mbb * ab;
      f_.tail(nj).noalias() += data_.M.topRightCorner(6, nj).transpose() * ab;
      a_.head<6>() = ab;
    }
    acc_[ks] = a_;
    tau_[ks] = f_.tail(nj);
    out_.base_residual[ks] = f_.head<3>().norm() / (mass * 9.81);
    int jm = 0;
    double r = 0.0;
    for (int j = 0; j < nj; ++j) {
      const double x = std::abs(tau_[ks](j)) / effort(j);
      if (!(x <= r)) {  // NaN-safe: a non-finite torque is reported, not skipped
        r = x;
        jm = j;
      }
    }
    out_.ratio[ks] = r;
    out_.joint[ks] = jm;
    if (!(r <= out_.max_ratio)) {
      out_.max_ratio = r;
      out_.max_stage = k;
      out_.max_joint = jm;
    }
    out_.max_base_residual = std::max(out_.max_base_residual, out_.base_residual[ks]);
  }
  return out_;
}

}  // namespace hc::mpc
