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
// Keeps the pool's helpers spinning for one MPC request (D-053); they are woken at its start, which overlaps the serial
// measured-state and configuration phases.
struct PoolHold {
  common::WorkerPool* pool;
  explicit PoolHold(common::WorkerPool* p) : pool(p) {
    if (pool != nullptr) pool->hold();
  }
  ~PoolHold() {
    if (pool != nullptr) pool->release();
  }
  PoolHold(const PoolHold&) = delete;
  PoolHold& operator=(const PoolHold&) = delete;
};
}  // namespace

CentroidalMpc::CentroidalMpc(const model::RobotModel& robot, const Eigen::VectorXd& q_nominal, MpcSettings settings)
    : robot_(robot), s_(settings), data_(robot.model()), q_nominal_(q_nominal) {
  ocp_ = std::make_unique<CentroidalOcp>(robot_, s_.ocp);
  solver_ = std::make_unique<ocp::SqpSolver>(*ocp_, qp::HpipmMode::Balance, std::max(s_.cold_start_iterations, s_.iterations),
                                             s_.qp_iter_max, ocp::QpStrategy::ProjectEqualities);
  if (s_.threads > 1) {
    pool_ = std::make_unique<common::WorkerPool>(s_.threads, s_.pool_spin_us, s_.thread_cpus);
    solver_->setWorkerPool(pool_.get());
  }
  // Nominal geometry: CoM relative to the base in the base frame of the nominal posture (identity base).
  Eigen::VectorXd qn = q_nominal_;
  qn.head<3>().setZero();
  qn.segment<4>(3) << 0, 0, 0, 1;
  com_minus_base_ = pinocchio::centerOfMass(robot_.model(), data_, qn);
  const int N = s_.ocp.N;
  xs_.assign(static_cast<std::size_t>(N + 1), Eigen::VectorXd::Zero(CentroidalOcp::kNxq));
  us_.assign(static_cast<std::size_t>(N), Eigen::VectorXd::Zero(CentroidalOcp::kNu));
  cand_xs_ = xs_;
  cand_us_ = us_;
  guess_stance_.assign(static_cast<std::size_t>(N + 1), {true, true});
  x_.setZero(CentroidalOcp::kNxq);
  x_ref_.setZero(CentroidalOcp::kNxq);
  u_ref_tmp_.setZero(CentroidalOcp::kNu);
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
  auto q = x_ref.tail(robot_.model().nq);  // written in place (no temporary configuration vector; D-053)
  q = q_nominal_;
  q.head<3>() = ps.com - R * com_minus_base_;
  const Eigen::Quaterniond quat(R);
  q.segment<4>(3) << quat.x(), quat.y(), quat.z(), quat.w();  // Pinocchio (x, y, z, w)
}

void CentroidalMpc::configure(double t, const planning::GaitPlanner& plan) {
  const auto t_cfg = std::chrono::steady_clock::now();
  double sampling_us = 0.0, refin_us = 0.0;
  const int N = s_.ocp.N;
  const double dt = s_.ocp.dt;
  transition_near_ = false;
  for (int k = 0; k <= N; ++k) {
    // Contact mode and foot targets of stage k from the plan at the stage MIDPOINT (the mode holding over
    // most of [t_k, t_k+1); robust to round-off at the boundaries; just after it, for a change exactly there: see
    // stageSampleTime); state reference at the node t_k.
    const auto t_s = std::chrono::steady_clock::now();
    const planning::PlanSample pm = plan.sample(stageSampleTime(t, k, N, dt));
    const planning::PlanSample ps = plan.sample(t + k * dt);
    sampling_us += usSince(t_s);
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
    ocp_->setComReference(k, ps.com);  // used with ocp.track_com (D-060)
    if (k < N) {
      const auto t_r = std::chrono::steady_clock::now();
      if (s_.lip_input_reference && s_.foothold_input_reference)
        ocp_->referenceInputAtSoles(pm.foot[0].foothold.translation(), pm.foot[1].foothold.translation(), pm.foot[0].stance, pm.foot[1].stance,
                                    pm.com_acc, pm.zmp, u_ref_tmp_);
      else if (s_.lip_input_reference) ocp_->referenceInput(data_, x_ref_, pm.foot[0].stance, pm.foot[1].stance, pm.com_acc, pm.zmp, u_ref_tmp_);
      else ocp_->referenceInput(data_, x_ref_, pm.foot[0].stance, pm.foot[1].stance, u_ref_tmp_);
      ocp_->setInputReference(k, u_ref_tmp_);
      refin_us += usSince(t_r);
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
  ph_.plan_sampling += sampling_us;
  ph_.reference_inputs += refin_us;
  ph_.ocp_config += usSince(t_cfg) - sampling_us - refin_us;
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
  const PoolHold hold(s_.pool_hold ? pool_.get() : nullptr);
  entry_ = std::chrono::steady_clock::now();
  request_ns_ = monotonicNs();
  ph_ = MpcPhaseTimes{};
  measuredState(q, v, x_);
  ph_.measured_state = usSince(entry_);
  configure(t, plan);
  const auto t_seed = std::chrono::steady_clock::now();
  for (int k = 0; k <= s_.ocp.N; ++k) xs_[static_cast<std::size_t>(k)] = x_;
  for (int k = 0; k < s_.ocp.N; ++k) us_[static_cast<std::size_t>(k)] = ocp_->inputReference(k);
  ph_.shift = usSince(t_seed);
  MpcTickInfo info = solveAndPublish(t, s_.cold_start_iterations, true, out);
  info.cold = true;
  return info;
}

MpcTickInfo CentroidalMpc::update(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v, const planning::GaitPlanner& plan,
                                  MpcPolicy& out, std::int64_t request_ns) {
  request_ns_ = request_ns > 0 ? request_ns : monotonicNs();
  if (!finiteState(q, v, robot_.model().nq, robot_.model().nv)) {
    MpcTickInfo info;
    info.reason = "invalid state";
    reseed_ = true;  // the next valid tick starts from its own measurement
    return info;
  }
  const PoolHold hold(s_.pool_hold ? pool_.get() : nullptr);
  entry_ = std::chrono::steady_clock::now();
  ph_ = MpcPhaseTimes{};
  measuredState(q, v, x_);
  ph_.measured_state = usSince(entry_);
  const auto t_shift = std::chrono::steady_clock::now();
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
  ph_.shift = usSince(t_shift);
  configure(t, plan);
  const bool reseeded = reseed_;
  if (reseed_) {  // previous tick rejected: start from this tick's measurement and the references
    const auto t_seed = std::chrono::steady_clock::now();
    for (int k = 0; k <= s_.ocp.N; ++k) xs_[static_cast<std::size_t>(k)] = x_;
    for (int k = 0; k < s_.ocp.N; ++k) us_[static_cast<std::size_t>(k)] = ocp_->inputReference(k);
    solver_->dropQpGuess();  // multipliers of another trajectory
    reseed_ = false;
    ph_.shift += usSince(t_seed);
  }
  MpcTickInfo info = solveAndPublish(t, reseeded ? s_.iterations_after_reject : s_.iterations, false, out);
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
  solver_->shiftQpGuess(n);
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
    case PlanFault::ExtraIterationFailure: ++fault_ticks_; break;  // applied to the extra iteration (solveAndPublish)
  }
}

MpcTickInfo CentroidalMpc::solveAndPublish(double t, int iterations, bool cold, MpcPolicy& out) {
  const auto t0 = std::chrono::steady_clock::now();
  MpcTickInfo info;
  ocp::SqpSettings ss;
  ss.max_iterations = iterations;
  ss.line_search = s_.line_search;
  ss.qp.iter_max = s_.qp_iter_max;
  ss.qp_warm_start = s_.qp_warm_start && !cold;  // D-059
  ss.warm_mu_shifted = s_.qp_warm_mu_shifted;
  ss.warm_mu_next = s_.qp_warm_mu_next;
  // Warm RTI ticks: no linearization at the returned iterate (D-053). The plan is certified by the gate's own nonlinear
  // evaluation; an adaptive iteration's solve() evaluates exactly that linearization, once. The cold start keeps it: its
  // convergence test needs the residuals at the last iterate.
  ss.final_linearization = cold;
  const auto ts = std::chrono::steady_clock::now();
  const ocp::SqpResult r = solver_->solve(x_, xs_, us_, ss);
  info.solve_us = usSince(ts);
  addSqp(r);
  info.status = r.status;
  info.iterations = r.iterations;
  info.stationarity = r.residuals_valid ? r.residuals.stationarity : std::numeric_limits<double>::quiet_NaN();
  info.primal = r.residuals_valid ? r.residuals.maxPrimal() : std::numeric_limits<double>::quiet_NaN();
  ocp::SqpStatus status = r.status;
  const bool extra_fault = fault_ticks_ > 0 && fault_ == PlanFault::ExtraIterationFailure;  // judged at the extra iteration
  const bool faulted = fault_ticks_ > 0 && !extra_fault;  // an injected fault is judged as injected (no adaptive repair)
  if (faulted) applyFault(status);
  info.status = status;
  bool usable = status == ocp::SqpStatus::Converged || status == ocp::SqpStatus::IterationLimit;
  // The gate runs on every plan, independently of the solver's status (D-041); publication needs both.
  info.gate = judgePlan(*ocp_, x_, xs_, us_, s_.gate, gate_ws_, pool_.get());
  ph_.gate += info.gate.gate_us;
  ++ph_.gate_passes;
  // Adaptive RTI (D-052; end-to-end deadline D-053): bounded extra iterations on a contact transition near the start of the
  // horizon or a rejection that iterating reduces. The gate's criteria are not changed.
  auto nonlinear = [](const char* why) {
    return std::strcmp(why, "defect") == 0 || std::strcmp(why, "defect_tail") == 0 || std::strcmp(why, "stance_residual") == 0 ||
           std::strcmp(why, "stance_residual_plan") == 0;
  };
  // Prediction of one more iteration (derivative pass, linearization, QP, step): the larger of this request's measured
  // iterations and a slowly decaying maximum over recent requests (contact transitions cost more QP iterations), times a
  // safety factor; plus this request's gate time and the policy copy.
  const double first_iteration_us = info.solve_us / std::max(1, r.iterations);
  if (!cold) iteration_cost_us_ = std::max(first_iteration_us, 0.98 * iteration_cost_us_);
  double gate_us = info.gate.gate_us;
  bool restored = false;
  while (s_.adaptive_iterations > info.extra_iterations && usable && !faulted) {
    const bool by_gate = !info.gate.pass && nonlinear(info.gate.reason);
    const bool by_transition = transition_near_ && info.extra_iterations == 0;
    if (!by_gate && !by_transition) break;
    const double age_us = 1e-3 * static_cast<double>(monotonicNs() - request_ns_);
    const double predicted = age_us + s_.adaptive_cost_factor * iteration_cost_us_ + gate_us + 50.0;  // 50 us: the copy
    info.predicted_end_us = predicted;
    if (predicted + s_.adaptive_margin_us > s_.adaptive_deadline_us) {
      info.budget_refused = true;
      break;
    }
    // A plan already certified (the transition trigger with a passing gate) is kept: published if the extra iteration
    // does not end certified (QP failure, gate rejection). Same request, same measured state and contact schedule.
    const bool have_candidate = info.gate.pass;
    PlanGate cand_gate;
    if (have_candidate) {
      for (std::size_t k = 0; k < xs_.size(); ++k) cand_xs_[k] = xs_[k];
      for (std::size_t k = 0; k < us_.size(); ++k) cand_us_[k] = us_[k];
      cand_gate = info.gate;
    }
    ocp::SqpSettings s1 = ss;
    s1.max_iterations = 1;
    const auto t1 = std::chrono::steady_clock::now();
    const ocp::SqpResult r1 = solver_->solve(x_, xs_, us_, s1);
    const double extra_us = usSince(t1);
    iteration_cost_us_ = std::max(iteration_cost_us_, extra_us);
    addSqp(r1);
    ++info.extra_iterations;
    if (info.extra_trigger[0] == '\0') info.extra_trigger = by_gate ? "gate" : "transition";
    info.iterations += r1.iterations;
    info.stationarity = r1.residuals_valid ? r1.residuals.stationarity : std::numeric_limits<double>::quiet_NaN();
    info.primal = r1.residuals_valid ? r1.residuals.maxPrimal() : std::numeric_limits<double>::quiet_NaN();
    status = r1.status;
    if (extra_fault) {  // test injection: the extra iteration is reported failed (its iterate is kept as computed)
      --fault_ticks_;
      status = ocp::SqpStatus::QpFailure;
    }
    info.status = status;
    usable = status == ocp::SqpStatus::Converged || status == ocp::SqpStatus::IterationLimit;
    info.gate = judgePlan(*ocp_, x_, xs_, us_, s_.gate, gate_ws_, pool_.get());
    gate_us = std::max(gate_us, info.gate.gate_us);
    ph_.gate += info.gate.gate_us;
    ++ph_.gate_passes;
    if (have_candidate && !(usable && info.gate.pass)) {
      for (std::size_t k = 0; k < xs_.size(); ++k) xs_[k] = cand_xs_[k];
      for (std::size_t k = 0; k < us_.size(); ++k) us_[k] = cand_us_[k];
      info.gate = cand_gate;
      status = ocp::SqpStatus::IterationLimit;
      info.status = status;
      usable = true;
      restored = true;
      break;  // the certified plan is published; no further iteration
    }
  }
  info.candidate_restored = restored;
  info.published = usable && info.gate.pass;
  info.reason = !usable ? "solver" : info.gate.reason;
  const int N = s_.ocp.N;
  const auto t_copy = std::chrono::steady_clock::now();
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
  ph_.policy_copy = usSince(t_copy);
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
  // Tags (D-053): stage-0 contact mode, a swing stage in the horizon, a contact transition near the start.
  info.stance0 = static_cast<std::uint8_t>((ocp_->stance(0, Side::Left) ? 1 : 0) | (ocp_->stance(0, Side::Right) ? 2 : 0));
  for (int k = 0; k <= N && !info.horizon_swing; ++k)
    info.horizon_swing = !ocp_->stance(k, Side::Left) || !ocp_->stance(k, Side::Right);
  info.transition_near = transition_near_;
  ph_.total = usSince(entry_);
  info.request_age_us = 1e-3 * static_cast<double>(monotonicNs() - request_ns_);
  info.phases = ph_;
  return info;
}

void CentroidalMpc::addSqp(const ocp::SqpResult& r) {
  const ocp::SqpTimings& tm = r.timings;
  ph_.eval_derivatives += tm.evaluate_derivatives;
  ph_.eval_values += tm.evaluate_values;
  ph_.linearize += tm.linearize;
  ph_.qp_project += tm.qp_project;
  ph_.qp_recreate += tm.qp_recreate;
  ph_.qp_pack += tm.qp_pack;
  ph_.qp_solve += tm.qp_solve;
  ph_.qp_unpack += tm.qp_unpack;
  ph_.qp_recover += tm.qp_recover;
  ph_.qp_scale += tm.qp_scale;
  ph_.qp_check += tm.qp_check;
  ph_.line_search += tm.line_search;
  ph_.residuals += tm.residuals;
  ph_.sqp_logging += tm.logging;
  ph_.sqp_total += r.time_total_us;
  ph_.eval_derivative_passes += tm.evaluations_derivatives;
  ph_.eval_value_passes += tm.evaluations_values;
  ph_.qp_iterations += r.qp_iterations;
  ph_.qp_cold_retries += r.cold_retries;
  ++ph_.sqp_calls;
  // Per-iteration records, appended in request order (adaptive iterations follow the base ones).
  int base = 0;
  while (base < MpcPhaseTimes::kMaxIter && ph_.iter_us[static_cast<std::size_t>(base)] > 0.0f) ++base;
  for (const auto& it : solver_->iterationLog()) {
    if (base >= MpcPhaseTimes::kMaxIter) break;
    const auto b = static_cast<std::size_t>(base++);
    ph_.iter_us[b] = static_cast<float>(it.time_us > 0.0 ? it.time_us : 1e-3);
    ph_.iter_qp_solve_us[b] = static_cast<float>(it.qp.solve_us);
    ph_.iter_qp_iterations[b] = it.qp.iterations;
  }
}

}  // namespace hc::mpc
