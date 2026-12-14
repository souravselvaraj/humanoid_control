#include "humanoid_mpc/centroidal_mpc.hpp"

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/centroidal.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>

namespace hc::mpc {

using model::Side;

namespace {
double usSince(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
}
}  // namespace

CentroidalMpc::CentroidalMpc(const model::RobotModel& robot, const Eigen::VectorXd& q_nominal, MpcSettings settings)
    : robot_(robot), s_(settings), data_(robot.model()), q_nominal_(q_nominal) {
  ocp_ = std::make_unique<CentroidalOcp>(robot_, s_.ocp);
  solver_ = std::make_unique<ocp::SqpSolver>(*ocp_, qp::HpipmMode::Balance, std::max(s_.cold_start_iterations, s_.iterations),
                                             s_.qp_iter_max, ocp::QpStrategy::ProjectEqualities);
  // Nominal geometry: CoM relative to the base in the base frame of the nominal posture (identity base).
  Eigen::VectorXd qn = q_nominal_;
  qn.head<3>().setZero();
  qn.segment<4>(3) << 0, 0, 0, 1;
  com_minus_base_ = pinocchio::centerOfMass(robot_.model(), data_, qn);
  const int N = s_.ocp.N;
  xs_.assign(static_cast<std::size_t>(N + 1), Eigen::VectorXd::Zero(CentroidalOcp::kNxq));
  us_.assign(static_cast<std::size_t>(N), Eigen::VectorXd::Zero(CentroidalOcp::kNu));
  guess_stance_.assign(static_cast<std::size_t>(N + 1), {true, true});
  x_.setZero(CentroidalOcp::kNxq);
  x_ref_.setZero(CentroidalOcp::kNxq);
  gate_ws_.allocate(*ocp_);
  // The gate judges every stage the WBC can sample within the policy's validity (D-041).
  s_.gate.stages = std::min(N, static_cast<int>(std::floor(s_.policy_validity / s_.ocp.dt + 1e-9)) + 1);
}

CentroidalMpc::~CentroidalMpc() = default;

MpcPolicy CentroidalMpc::makePolicy() const {
  MpcPolicy p;
  p.allocate(s_.ocp.N, CentroidalOcp::kNxq, CentroidalOcp::kNu);
  p.dt = s_.ocp.dt;
  return p;
}

void CentroidalMpc::measuredState(const Eigen::VectorXd& q, const Eigen::VectorXd& v, Eigen::VectorXd& x) {
  pinocchio::computeCentroidalMomentum(robot_.model(), data_, q, v);  // h_G about the CoM, world axes [lin; ang]
  x.resize(CentroidalOcp::kNxq);
  x.head<3>() = data_.hg.linear() / robot_.mass();
  x.segment<3>(3) = data_.hg.angular() / robot_.mass();
  x.tail(robot_.model().nq) = q;
}

// State reference of one stage: momentum from the planned CoM velocity (no angular momentum), base under
// the planned CoM at the planned heading (nominal CoM-base offset rotated by the heading), nominal joints.
void CentroidalMpc::stateReference(const planning::PlanSample& ps, Eigen::VectorXd& x_ref) const {
  x_ref.setZero(CentroidalOcp::kNxq);
  x_ref.head<3>() = ps.com_vel;
  const Eigen::Matrix3d R = Eigen::AngleAxisd(ps.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  Eigen::VectorXd q = q_nominal_;
  q.head<3>() = ps.com - R * com_minus_base_;
  const Eigen::Quaterniond quat(R);
  q.segment<4>(3) << quat.x(), quat.y(), quat.z(), quat.w();  // Pinocchio (x, y, z, w)
  x_ref.tail(robot_.model().nq) = q;
}

void CentroidalMpc::configure(double t, const planning::GaitPlanner& plan) {
  const int N = s_.ocp.N;
  const double dt = s_.ocp.dt;
  transition_near_ = false;
  for (int k = 0; k <= N; ++k) {
    // Contact mode and foot targets of stage k from the plan at the stage MIDPOINT (the mode holding over
    // most of [t_k, t_k+1); robust to round-off at the boundaries); state reference at the node t_k.
    const planning::PlanSample pm = plan.sample(t + (k < N ? (k + 0.5) * dt : k * dt));
    const planning::PlanSample ps = plan.sample(t + k * dt);
    ocp_->setStance(k, pm.foot[0].stance, pm.foot[1].stance);
    for (int i = 0; i < 2; ++i) {
      const planning::FootPlan& f = pm.foot[static_cast<std::size_t>(i)];
      ocp_->setFoothold(k, static_cast<Side>(i), f.foothold);
      if (!f.stance) {
        const planning::FootPlan& fn = ps.foot[static_cast<std::size_t>(i)];
        ocp_->setSwingTarget(k, static_cast<Side>(i), fn.stance ? f.pose : fn.pose, fn.stance ? f.vel : fn.vel);
      }
      // Lift-off ramp: a stance foot's normal force is capped at m g (time to lift-off) / unload_time.
      const double ttl = pm.foot[static_cast<std::size_t>(i)].stance ? pm.time_to_liftoff[i] - 0.5 * dt : 1e9;
      ocp_->setNormalForceLimit(k, static_cast<Side>(i),
                                s_.unload_time > 0.0 && ttl < s_.unload_time ? std::max(0.0, ttl) / s_.unload_time * robot_.mass() * 9.81
                                                                            : std::numeric_limits<double>::infinity());
    }
    stateReference(ps, x_ref_);
    ocp_->setStateReference(k, x_ref_);
    if (k < N) {
      ocp_->setInputReference(k, s_.lip_input_reference
                                     ? ocp_->referenceInput(x_ref_, pm.foot[0].stance, pm.foot[1].stance, pm.com_acc, pm.zmp)
                                     : ocp_->referenceInput(x_ref_, pm.foot[0].stance, pm.foot[1].stance));
      // A stage whose contact mode differs from the guess's gets the reference wrenches (the guess's
      // wrench on a newly swinging foot would violate the swing equality by its full size).
      auto& g = guess_stance_[static_cast<std::size_t>(k)];
      if (g[0] != pm.foot[0].stance || g[1] != pm.foot[1].stance) {
        us_[static_cast<std::size_t>(k)].head<12>() = ocp_->inputReference(k).head<12>();
        if (k <= 2) transition_near_ = true;
      }
    }
    guess_stance_[static_cast<std::size_t>(k)] = {pm.foot[0].stance, pm.foot[1].stance};
  }
}

namespace {
bool finiteState(const Eigen::VectorXd& q, const Eigen::VectorXd& v, Eigen::Index nq, Eigen::Index nv) {
  return q.size() == nq && v.size() == nv && q.allFinite() && v.allFinite() && std::abs(q.segment<4>(3).norm() - 1.0) <= 1e-6;
}
}  // namespace

MpcTickInfo CentroidalMpc::initialize(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v, const planning::GaitPlanner& plan,
                                      MpcPolicy& out) {
  if (!finiteState(q, v, robot_.model().nq, robot_.model().nv)) {  // never evaluated (Pinocchio) on an invalid state
    MpcTickInfo info;
    info.reason = "invalid state";
    reseed_ = true;
    return info;
  }
  measuredState(q, v, x_);
  configure(t, plan);
  for (int k = 0; k <= s_.ocp.N; ++k) xs_[static_cast<std::size_t>(k)] = x_;
  for (int k = 0; k < s_.ocp.N; ++k) us_[static_cast<std::size_t>(k)] = ocp_->inputReference(k);
  return solveAndPublish(t, s_.cold_start_iterations, out);
}

MpcTickInfo CentroidalMpc::update(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v, const planning::GaitPlanner& plan,
                                  MpcPolicy& out) {
  if (!finiteState(q, v, robot_.model().nq, robot_.model().nv)) {
    MpcTickInfo info;
    info.reason = "invalid state";
    reseed_ = true;  // the next valid tick starts from its own measurement
    return info;
  }
  measuredState(q, v, x_);
  // Shift the warm start by the elapsed time since its stage 0 (whole stages; D-041): one stage when every MPC
  // period is solved, more after skipped requests or a stall. Beyond the horizon (or backwards): re-seed.
  if (!reseed_) {
    // Nearest whole stage: the warm start is only a guess, so a fraction of a stage of misalignment (an off-grid
    // request) degrades it slightly; a guess older than the horizon, or from the future, is useless.
    const double stages = (t - guess_t0_) / s_.ocp.dt;
    long n = std::lround(stages);
    if (!s_.shift_by_elapsed_time) n = 1;  // pre-review behaviour (comparison only)
    if (!std::isfinite(stages) || n < 0 || n >= s_.ocp.N) reseed_ = true;
    else shiftGuess(static_cast<int>(n));
    last_shift_ = reseed_ ? -1 : static_cast<int>(n);
  } else {
    last_shift_ = -1;
  }
  configure(t, plan);
  const bool reseeded = reseed_;
  if (reseed_) {  // previous tick rejected: start from this tick's measurement and the references
    for (int k = 0; k <= s_.ocp.N; ++k) xs_[static_cast<std::size_t>(k)] = x_;
    for (int k = 0; k < s_.ocp.N; ++k) us_[static_cast<std::size_t>(k)] = ocp_->inputReference(k);
    reseed_ = false;
  }
  MpcTickInfo info = solveAndPublish(t, reseeded ? s_.iterations_after_reject : s_.iterations, out);
  info.reseeded = reseeded;
  info.shifted = last_shift_;
  return info;
}

void CentroidalMpc::shiftGuess(int n) {
  if (n <= 0) return;
  const int N = s_.ocp.N;
  // Stage k takes stage k + n; the last n stages repeat the final state and input (configure() resets the
  // inputs of stages whose contact mode changed).
  for (int k = 0; k <= N; ++k) xs_[static_cast<std::size_t>(k)] = xs_[static_cast<std::size_t>(std::min(k + n, N))];
  for (int k = 0; k < N; ++k) us_[static_cast<std::size_t>(k)] = us_[static_cast<std::size_t>(std::min(k + n, N - 1))];
  for (int k = 0; k <= N; ++k) guess_stance_[static_cast<std::size_t>(k)] = guess_stance_[static_cast<std::size_t>(std::min(k + n, N))];
}

void CentroidalMpc::applyFault(ocp::SqpStatus& status) {
  --fault_ticks_;
  const int N = s_.ocp.N;
  switch (fault_) {
    case PlanFault::None: break;
    case PlanFault::NonFinite: us_[static_cast<std::size_t>(N - 1)](0) = std::numeric_limits<double>::quiet_NaN(); break;
    case PlanFault::InitialState: xs_[0](6) += 0.01; break;  // base x (storage: hbar 6, then q)
    case PlanFault::Defect: xs_[3](6) += 0.005; break;
    case PlanFault::LateFriction: {
      auto& u = us_[std::min<std::size_t>(5, static_cast<std::size_t>(N - 1))];
      u(0) = 2.0 * s_.ocp.mu * std::max(u(2), 50.0);  // left f_x at twice the cone (f_z at least 50 N)
      u(2) = std::max(u(2), 50.0);
      break;
    }
    case PlanFault::SolverFailure: status = ocp::SqpStatus::QpFailure; break;
  }
}

MpcTickInfo CentroidalMpc::solveAndPublish(double t, int iterations, MpcPolicy& out) {
  const auto t0 = std::chrono::steady_clock::now();
  MpcTickInfo info;
  ocp::SqpSettings ss;
  ss.max_iterations = iterations;
  ss.line_search = s_.line_search;
  ss.qp.iter_max = s_.qp_iter_max;
  const auto ts = std::chrono::steady_clock::now();
  const ocp::SqpResult r = solver_->solve(x_, xs_, us_, ss);
  info.solve_us = usSince(ts);
  info.status = r.status;
  info.iterations = r.iterations;
  info.stationarity = r.residuals.stationarity;
  info.primal = r.residuals.maxPrimal();
  ocp::SqpStatus status = r.status;
  const bool faulted = fault_ticks_ > 0;  // an injected fault is judged as injected (no adaptive iteration repairs it)
  if (faulted) applyFault(status);
  info.status = status;
  bool usable = status == ocp::SqpStatus::Converged || status == ocp::SqpStatus::IterationLimit;
  // The gate runs on every plan, independently of the solver's status (D-041); publication needs both.
  info.gate = judgePlan(*ocp_, x_, xs_, us_, s_.gate, gate_ws_);
  // Adaptive RTI (D-052): bounded extra iterations on a contact transition near the start of the horizon or a rejection
  // that iterating reduces, within the measured time budget. The gate's criteria are not changed.
  auto nonlinear = [](const char* why) {
    return std::strcmp(why, "defect") == 0 || std::strcmp(why, "defect_tail") == 0 || std::strcmp(why, "stance_residual") == 0 ||
           std::strcmp(why, "stance_residual_plan") == 0;
  };
  const double per_iteration_us = info.solve_us / std::max(1, r.iterations);
  while (s_.adaptive_iterations > info.extra_iterations && usable && !faulted) {
    const bool by_gate = !info.gate.pass && nonlinear(info.gate.reason);
    const bool by_transition = transition_near_ && info.extra_iterations == 0;
    if (!by_gate && !by_transition) break;
    if (usSince(t0) + per_iteration_us > s_.adaptive_budget_us) {
      info.budget_refused = true;
      break;
    }
    ocp::SqpSettings s1 = ss;
    s1.max_iterations = 1;
    const ocp::SqpResult r1 = solver_->solve(x_, xs_, us_, s1);
    ++info.extra_iterations;
    if (info.extra_trigger[0] == '\0') info.extra_trigger = by_gate ? "gate" : "transition";
    info.iterations += r1.iterations;
    info.stationarity = r1.residuals.stationarity;
    info.primal = r1.residuals.maxPrimal();
    status = r1.status;
    info.status = status;
    usable = status == ocp::SqpStatus::Converged || status == ocp::SqpStatus::IterationLimit;
    info.gate = judgePlan(*ocp_, x_, xs_, us_, s_.gate, gate_ws_);
  }
  info.published = usable && info.gate.pass;
  info.reason = !usable ? "solver" : info.gate.reason;
  const int N = s_.ocp.N;
  if (info.published) {
    for (int k = 0; k <= N; ++k) {
      out.xs[static_cast<std::size_t>(k)] = xs_[static_cast<std::size_t>(k)];
      out.stance[static_cast<std::size_t>(k)] = {ocp_->stance(k, Side::Left), ocp_->stance(k, Side::Right)};
    }
    for (int k = 0; k < N; ++k) out.us[static_cast<std::size_t>(k)] = us_[static_cast<std::size_t>(k)];
    out.t0 = t;
    out.dt = s_.ocp.dt;
    out.N = N;
    out.valid_until = t + std::min(s_.policy_validity, N * s_.ocp.dt);
    out.valid = true;
    ++out.seq;
  }
  // Warm start of the next tick (D-041). The iterate refers to t (its stage 0); update() shifts it by the time that
  // actually elapses. A plan the gate rejected on a physical criterion (dynamics defect, constraint, stance row) is
  // finite and one RTI iteration from consistent: continuing from it lets the next iteration contract the residual.
  // Re-seeding at the next measurement (a constant-state guess, one iteration) is reserved for unusable iterates
  // (solver failure, non-finite, initial-state inconsistency): re-seeded plans violated the stance rows of their
  // later stages by 2-4 cm/s, so re-seeding after every rejection cascaded into rejections and a stale policy.
  const bool unusable = !usable || !info.gate.finite || std::strcmp(info.gate.reason, "initial_state") == 0;
  if (unusable) reseed_ = true;
  guess_t0_ = t;
  info.total_us = usSince(t0);
  return info;
}

}  // namespace hc::mpc
