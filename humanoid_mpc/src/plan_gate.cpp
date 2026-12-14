#include "humanoid_mpc/plan_gate.hpp"

#include "humanoid_common/worker_pool.hpp"

#include <algorithm>
#include <chrono>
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

void GateWorkspace::allocate(const CentroidalOcp& ocp) {
  const int N = ocp.horizon();
  e.resize(static_cast<std::size_t>(N));
  for (int k = 0; k < N; ++k) e[static_cast<std::size_t>(k)].allocate(ocp.structure(k), CentroidalOcp::kNxq, CentroidalOcp::kNx);
  d.setZero(CentroidalOcp::kNx);
  dk.assign(static_cast<std::size_t>(N), Eigen::VectorXd::Zero(CentroidalOcp::kNx));
  data = std::make_unique<pinocchio::Data>(ocp.robot().model());
}

PlanGate judgePlan(const CentroidalOcp& ocp, const Eigen::VectorXd& x_init, const std::vector<Eigen::VectorXd>& xs,
                   const std::vector<Eigen::VectorXd>& us, const GateSettings& s) {
  GateWorkspace ws;
  ws.allocate(ocp);
  return judgePlan(ocp, x_init, xs, us, s, ws);
}

PlanGate judgePlan(const CentroidalOcp& ocp, const Eigen::VectorXd& x_init, const std::vector<Eigen::VectorXd>& xs,
                   const std::vector<Eigen::VectorXd>& us, const GateSettings& s, GateWorkspace& ws, common::WorkerPool* pool) {
  const auto t0 = std::chrono::steady_clock::now();
  PlanGate g;
  auto fail = [&](bool bad, const char* why) {  // first failed criterion; NaN-safe callers pass !(x <= tol)
    if (bad && g.pass) {
      g.pass = false;
      g.reason = why;
    }
  };
  auto done = [&]() {
    g.gate_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    return g;
  };
  const int N = ocp.horizon();
  if (static_cast<int>(ws.e.size()) != N) ws.allocate(ocp);
  // ---- finiteness of the whole plan (nothing else is evaluated on a non-finite plan) ---------------------
  g.finite = x_init.allFinite();
  for (int k = 0; k <= N && g.finite; ++k) g.finite = xs[static_cast<std::size_t>(k)].allFinite();
  for (int k = 0; k < N && g.finite; ++k) g.finite = us[static_cast<std::size_t>(k)].allFinite();
  if (!g.finite) {
    fail(true, "non_finite");
    return done();
  }
  // ---- initial-state consistency ------------------------------------------------------------------------
  ocp.difference(0, x_init, xs[0], ws.d);
  g.initial_state_error = ws.d.lpNorm<Eigen::Infinity>();
  // ---- nonlinear dynamics defects over the whole horizon ------------------------------------------------
  // dx layout: hbar (lin 3, ang 3) | base (position 3, orientation 3; Pinocchio LOCAL) | joints 23.
  double worst_ratio = 0.0;
  const int Kj = std::min(s.stages, N);  // judged (sampled) stages: window thresholds; beyond: tail_factor
  // Nonlinear evaluations of every stage (stage-local: evaluate(k) uses the OCP's stage-k scratch), possibly in parallel;
  // the criteria below are reduced in stage order exactly as the serial loop did (D-053).
  auto stage = [&](int k) {
    const auto ks = static_cast<std::size_t>(k);
    ocp.evaluate(k, xs[ks], us[ks], false, ws.e[ks]);
    ocp.difference(k + 1, xs[ks + 1], ws.e[ks].f, ws.dk[ks]);  // F(x_k, u_k) (-) x_k+1
  };
  if (s.check_defects) {
    if (pool != nullptr) pool->run(N, stage);
    else
      for (int k = 0; k < N; ++k) stage(k);
  }
  for (int k = 0; k < N && s.check_defects; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    ws.d = ws.dk[ks];
    const double dh = ws.d.segment<3>(0).lpNorm<Eigen::Infinity>(), da = ws.d.segment<3>(3).lpNorm<Eigen::Infinity>();
    const double dp = ws.d.segment<3>(6).lpNorm<Eigen::Infinity>(), dr = ws.d.segment<3>(9).lpNorm<Eigen::Infinity>();
    const double dj = ws.d.tail(CentroidalOcp::kNj).lpNorm<Eigen::Infinity>();
    if (!ws.d.allFinite() || !ws.e[ks].g.allFinite()) {
      // A finite plan whose nonlinear evaluation is not finite is unusable as a warm start too (D-053: the SQP no longer
      // evaluates the full-step trial point itself; this is where that evaluation happens).
      g.finite = false;
      fail(true, "non_finite");
      return done();
    }
    const std::array<double, 5> dg{{dh, da, dp, dr, dj}};
    std::array<double*, 5> gm{{&g.defect_hlin, &g.defect_hang, &g.defect_pos, &g.defect_ori, &g.defect_joint}};
    for (std::size_t i = 0; i < 5; ++i)
      if (dg[i] > *gm[i]) {
        *gm[i] = dg[i];
        g.defect_group_stage[i] = k;
      }
    if (k < PlanGate::kMaxStages) {
      g.stage_hang[static_cast<std::size_t>(k)] = static_cast<float>(da);
      g.stage_pos[static_cast<std::size_t>(k)] = static_cast<float>(dp);
      g.stage_ori[static_cast<std::size_t>(k)] = static_cast<float>(dr);
    }
    const double scale = k < Kj ? 1.0 : s.tail_factor;
    const double ratio = std::max({dh / s.defect_hlin, da / s.defect_hang, dp / s.defect_pos, dr / s.defect_ori, dj / s.defect_joint}) / scale;
    if (ratio > worst_ratio) {
      worst_ratio = ratio;
      g.defect_stage = k;
      g.defect_in_tail = k >= Kj;
    }
  }
  // ---- physical constraints on the stages the WBC can sample --------------------------------------------
  const auto& L = ocp.robot().limits();
  const int K = std::min(s.stages, N);
  g.stages_judged = K;
  for (int k = 0; k < K; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    wrenchMetrics(ocp, k, us[ks], g);
    const Eigen::VectorXd& x = xs[ks];
    const auto qj = x.tail(CentroidalOcp::kNj);
    g.joint_limit_violation = std::max({g.joint_limit_violation, (L.q_min - qj).maxCoeff(), (qj - L.q_max).maxCoeff()});
    g.joint_vel_violation = std::max(g.joint_vel_violation, (us[ks].tail(CentroidalOcp::kNj).cwiseAbs() - L.v_max).maxCoeff());
    if (k == 0) continue;
    // Stance rows of stages k >= 1 at the plan's own states (the stabilized rows J v + kc e of the OCP).
    for (int i = 0; i < 2; ++i) {
      if (!ocp.stance(k, static_cast<model::Side>(i))) continue;
      g.stance_res_max = std::max(g.stance_res_max, ws.e[ks].g.segment<3>(CentroidalOcp::kRowStance + 6 * i).norm());
      g.stance_res_max_ang = std::max(g.stance_res_max_ang, ws.e[ks].g.segment<3>(CentroidalOcp::kRowStance + 6 * i + 3).norm());
    }
  }
  // Stage 0: the stabilized stance rows at the MEASURED state (the rows the WBC's contact constraints mirror).
  const auto ss = ocp.soleState(*ws.data, ws.sole, x_init, us[0]);
  ocp.evaluate(0, x_init, us[0], false, ws.e[0]);
  for (int i = 0; i < 2; ++i) {
    if (!ocp.stance(0, static_cast<model::Side>(i))) continue;
    g.sole_vel_lin = std::max(g.sole_vel_lin, ss.velocity[i].head<3>().norm());
    g.sole_vel_ang = std::max(g.sole_vel_ang, ss.velocity[i].tail<3>().norm());
    g.stance_res_lin = std::max(g.stance_res_lin, ws.e[0].g.segment<3>(CentroidalOcp::kRowStance + 6 * i).norm());
    g.stance_res_ang = std::max(g.stance_res_ang, ws.e[0].g.segment<3>(CentroidalOcp::kRowStance + 6 * i + 3).norm());
  }
  // NaN-safe comparisons: "not within tolerance" fails.
  fail(!(g.initial_state_error <= s.initial_state), "initial_state");
  fail(!(worst_ratio <= 1.0), g.defect_in_tail ? "defect_tail" : "defect");
  fail(!(g.cone_violation <= s.cone_violation), "cone");
  fail(!(g.friction_use <= s.friction_use), "friction");
  fail(!(g.swing_wrench <= s.swing_wrench), "swing_wrench");
  fail(!(g.stance_res_lin <= s.stance_residual_lin && g.stance_res_ang <= s.stance_residual_ang), "stance_residual");
  // The same physical limits on the stance rows of every later judged stage (a planned stance foot sliding).
  fail(!(g.stance_res_max <= s.stance_residual_lin && g.stance_res_max_ang <= s.stance_residual_ang), "stance_residual_plan");
  fail(!(g.joint_limit_violation <= s.joint_limit), "joint_limit");
  fail(!(g.joint_vel_violation <= s.joint_velocity), "joint_velocity");
  fail(!(g.fz_ceiling_violation <= s.fz_ceiling), "fz_ceiling");
  return done();
}

}  // namespace hc::mpc
