#include "humanoid_mpc/plan_gate.hpp"

#include <algorithm>
#include <cmath>

namespace hc::mpc {

using model::Side;

void wrenchMetrics(const CentroidalOcp& ocp, int k, const Eigen::VectorXd& u, PlanGate& g) {
  const double mu = ocp.settings().mu, X = ocp.settings().sole_half_x, Y = ocp.settings().sole_half_y;
  for (int i = 0; i < 2; ++i) {
    const Eigen::Vector3d f = u.segment<3>(6 * i), tq = u.segment<3>(6 * i + 3);
    if (!ocp.stance(k, static_cast<Side>(i))) {
      g.swing_wrench = std::max({g.swing_wrench, f.lpNorm<Eigen::Infinity>(), tq.lpNorm<Eigen::Infinity>()});
      continue;
    }
    const double ceiling = ocp.normalForceLimit(k, static_cast<Side>(i));
    if (std::isfinite(ceiling)) g.fz_ceiling_violation = std::max(g.fz_ceiling_violation, f.z() - ceiling);
    const Eigen::Matrix3d RA = ocp.foothold(k, static_cast<Side>(i)).rotation();  // the stage's own foothold
    Eigen::Matrix<double, 6, 1> wl;
    wl.head<3>() = RA.transpose() * f;
    wl.tail<3>() = RA.transpose() * tq;
    g.cone_violation = std::max(g.cone_violation, (ocp.cone() * wl).maxCoeff());
    const double fz = wl(2);
    if (fz <= 1e-9) {  // unloaded stance foot: no CoP; counted, friction ratio undefined
      ++g.unloaded_stance;
      continue;
    }
    g.friction_use = std::max(g.friction_use, wl.head<2>().norm() / (mu * fz));
    const double copx = -wl(4) / fz, copy = wl(3) / fz;
    g.cop_margin_mm = std::min(g.cop_margin_mm, 1e3 * std::min(X - std::abs(copx), Y - std::abs(copy)));
  }
}

PlanGate judgePlan(const CentroidalOcp& ocp, const Eigen::VectorXd& x_init, const std::vector<Eigen::VectorXd>& xs,
                   const std::vector<Eigen::VectorXd>& us, const GateSettings& s) {
  PlanGate g;
  const auto& L = ocp.robot().limits();
  const int K = std::min(s.stages, ocp.horizon());
  for (int k = 0; k < K; ++k) {
    wrenchMetrics(ocp, k, us[static_cast<std::size_t>(k)], g);
    const Eigen::VectorXd qj = xs[static_cast<std::size_t>(k)].tail(CentroidalOcp::kNj);
    g.joint_limit_violation = std::max({g.joint_limit_violation, (L.q_min - qj).maxCoeff(), (qj - L.q_max).maxCoeff()});
    g.joint_vel_violation =
        std::max(g.joint_vel_violation, (us[static_cast<std::size_t>(k)].tail(CentroidalOcp::kNj).cwiseAbs() - L.v_max).maxCoeff());
  }
  const auto ss = ocp.soleState(x_init, us[0]);
  ocp::StageEvaluation e0;
  e0.allocate(ocp.structure(0), CentroidalOcp::kNxq, CentroidalOcp::kNx);
  ocp.evaluate(0, x_init, us[0], false, e0);
  for (int i = 0; i < 2; ++i) {
    if (!ocp.stance(0, static_cast<Side>(i))) continue;
    g.sole_vel_lin = std::max(g.sole_vel_lin, ss.velocity[i].head<3>().norm());
    g.sole_vel_ang = std::max(g.sole_vel_ang, ss.velocity[i].tail<3>().norm());
    g.stance_res_lin = std::max(g.stance_res_lin, e0.g.segment<3>(CentroidalOcp::kRowStance + 6 * i).norm());
    g.stance_res_ang = std::max(g.stance_res_ang, e0.g.segment<3>(CentroidalOcp::kRowStance + 6 * i + 3).norm());
  }
  auto fail = [&](bool bad, const char* why) {
    if (bad && g.pass) {
      g.pass = false;
      g.reason = why;
    }
  };
  fail(g.cone_violation > s.cone_violation, "cone");
  fail(g.friction_use > s.friction_use, "friction");
  fail(g.swing_wrench > s.swing_wrench, "swing_wrench");
  fail(g.stance_res_lin > s.stance_residual_lin || g.stance_res_ang > s.stance_residual_ang, "stance_residual");
  fail(g.joint_limit_violation > s.joint_limit, "joint_limit");
  fail(g.joint_vel_violation > s.joint_velocity, "joint_velocity");
  fail(g.fz_ceiling_violation > s.fz_ceiling, "fz_ceiling");
  return g;
}

}  // namespace hc::mpc
