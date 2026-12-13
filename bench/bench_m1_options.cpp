// M1 option comparison (docs/DECISIONS.md D-017): O1 (SQP + projected HPIPM), O2 (experimental
// NLP-level interior point), O3 (OCS2-style relaxed barriers; REFERENCE only). One judge for all:
// test::evaluateOriginal on the ORIGINAL problem (defects, equality and inequality violation from
// h(x,u)); O1/O2 additionally report their NLP KKT residuals (identical definition).
//
// Part P: closed-loop pendulum (N = 30, dt = 0.05, 200 ticks, RK4 plant with 10 substeps, unmodelled
//   0.2 N m torque). Scenarios: A disturbance; B + impulse 1.5 rad/s at t = 1 s; C start at pi - 0.4
//   (not holdable with |u| <= 2). Budgets per tick: fixed iterations, adaptive, converged. Inputs sent
//   to the plant are saturated at |u| <= u_max (physical actuator); O3's planned input violation is
//   reported separately. O1+rec: on QpFailure the tick is re-solved with exact-L1 soft state
//   constraints (elastic recovery prototype): slack > 1e-6 => physically infeasible, failure of both
//   => numerical failure.
// Part S: synthetic humanoid-shaped nonlinear OCPs (x+ = Ax + Bu + b + 0.3 tanh(Mx)), contact schedule
//   moving by one stage per tick; cold convergence and warm RTI ticks.
// Usage: bench_m1_options [cpu] [parts: P S C] [rti ticks]
#include "humanoid_optimization/ocp/nlp_ipm_solver.hpp"
#include "humanoid_optimization/ocp/sqp_solver.hpp"
#include "support/dense_qp.hpp"
#include "support/original_problem.hpp"
#include "support/problems/linear_ocp.hpp"
#include "support/problems/pendulum.hpp"
#include "support/problems/relaxed_barrier.hpp"
#include "support/random_ocp_qp.hpp"
#include "timing.hpp"

#include <proxsuite/proxqp/dense/dense.hpp>
#include <sched.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <vector>

using namespace hc;
using Eigen::VectorXd;

namespace {

void pinToCpu(int cpu) {
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(cpu, &set);
  if (sched_setaffinity(0, sizeof(set), &set) != 0) std::perror("sched_setaffinity");
}

double median(std::vector<double> v) {
  if (v.empty()) return std::nan("");
  std::sort(v.begin(), v.end());
  return v[v.size() / 2];
}
double maxOf(const std::vector<double>& v) { return v.empty() ? std::nan("") : *std::max_element(v.begin(), v.end()); }

// Outcome of one controller call (one MPC tick or one cold solve).
struct Out {
  bool usable = false;
  std::string status;
  int iterations = 0, eval_d = 0, eval_v = 0;
  double us = 0.0, eval_us = 0.0, nlp_primal = std::nan(""), nlp_stat = std::nan("");
  bool recreated = false, recovered = false, physically_infeasible = false;
  double alpha = std::nan(""), alpha_boundary = std::nan("");  // O2 diagnostics
  std::map<std::string, double> t;  // timing breakdown (us) of this call
};

// A controller: solve(x_init, xs, us) and an optional receding-horizon shift of internal state.
struct Controller {
  std::string name;
  std::function<Out(const VectorXd&, std::vector<VectorXd>&, std::vector<VectorXd>&)> solve;
  std::function<void()> shift = [] {};
  // Converge with the SAME solver (and its internal state, e.g. O2 slacks/duals) before RTI ticks.
  std::function<Out(const VectorXd&, std::vector<VectorXd>&, std::vector<VectorXd>&)> converge;
};

Out fromSqp(const ocp::SqpResult& r) {
  Out o;
  o.usable = r.status == ocp::SqpStatus::Converged || r.status == ocp::SqpStatus::IterationLimit;
  o.status = std::string(ocp::toString(r.status)) + "/" + ocp::toString(r.stop);
  o.iterations = r.iterations;
  o.eval_d = r.timings.evaluations_derivatives;
  o.eval_v = r.timings.evaluations_values;
  o.us = r.time_total_us;
  o.eval_us = r.timings.evaluate_derivatives + r.timings.evaluate_values;
  if (r.iterations > 0) { o.nlp_primal = r.residuals.maxPrimal(); o.nlp_stat = r.residuals.stationarity; }
  o.recreated = r.timings.qp_recreate > 0.0;
  const auto& t = r.timings;
  o.t = {{"eval", t.evaluate_derivatives + t.evaluate_values}, {"linearize", t.linearize}, {"project", t.qp_project},
         {"recreate", t.qp_recreate}, {"pack", t.qp_pack}, {"hpipm", t.qp_solve}, {"recover", t.qp_recover + t.qp_unpack},
         {"kkt_check", t.qp_check}, {"line_search", t.line_search}, {"residuals", t.residuals}};
  return o;
}

Out fromIpm(const ocp::IpmResult& r) {
  Out o;
  o.usable = r.status == ocp::IpmStatus::Converged || r.status == ocp::IpmStatus::IterationLimit;
  o.status = std::string(ocp::toString(r.status)) + "/" + ocp::toString(r.stop);
  o.iterations = r.iterations;
  o.eval_d = r.timings.evaluations_derivatives;
  o.eval_v = r.timings.evaluations_values;
  o.us = r.time_total_us;
  o.eval_us = r.timings.evaluate_derivatives + r.timings.evaluate_values;
  if (r.iterations > 0) { o.nlp_primal = r.residuals.maxPrimal(); o.nlp_stat = r.residuals.stationarity; }
  const auto& t = r.timings;
  o.t = {{"eval", t.evaluate_derivatives + t.evaluate_values}, {"linearize", t.linearize}, {"condense", t.condense},
         {"project", t.qp_project}, {"pack", t.qp_pack}, {"hpipm", t.qp_solve}, {"recover", t.qp_recover},
         {"step_check", t.qp_check}, {"step", t.step}, {"line_search", t.line_search}, {"residuals", t.residuals}};
  return o;
}

// ProxQP feasibility verdict on failing O1 QPs (parts S/F). Off in part C: dense ProxQP on the poorly
// conditioned family needs minutes per QP (observed), so its failures are classified by status only.
bool g_proxqp_verdict = true;

// ---- controller factories (each owns its solver) -------------------------------------------------
Controller sqpController(const std::string& name, const ocp::NonlinearOcp& p, ocp::SqpSettings s, int qp_cap = 200) {
  auto solver = std::make_shared<ocp::SqpSolver>(p, qp::HpipmMode::Balance, 200, qp_cap, ocp::QpStrategy::ProjectEqualities);
  Controller c;
  c.name = name;
  c.converge = [solver, s](const VectorXd& x, std::vector<VectorXd>& xs, std::vector<VectorXd>& us) {
    ocp::SqpSettings full = s;
    full.max_iterations = 100;
    full.rti_primal_threshold = full.rti_stationarity_threshold = -1.0;
    return fromSqp(solver->solve(x, xs, us, full));
  };
  c.solve = [solver, s](const VectorXd& x, std::vector<VectorXd>& xs, std::vector<VectorXd>& us) {
            Out o = fromSqp(solver->solve(x, xs, us, s));
            // Diagnose QP failures: HPIPM / projection status of the failing QP.
            if (!o.usable && g_proxqp_verdict && !solver->iterationLog().empty()) {
              o.status += std::string(":") + qp::toString(solver->iterationLog().back().qp.status);
              // Independent feasibility verdict on the failing QP (ProxQP dense, infeasibility detection).
              const test::DenseQp d = test::toDense(solver->lastQp());
              proxsuite::proxqp::dense::QP<double> pq(d.nz, static_cast<int>(d.A.rows()), static_cast<int>(d.C.rows()));
              pq.settings.eps_abs = 1e-9;
              pq.settings.eps_rel = 0.0;
              pq.settings.max_iter = 20000;
              pq.init(d.H, d.g, d.A, d.b, d.C, d.l, d.u);
              pq.solve();
              const auto st = pq.results.info.status;
              o.status += st == proxsuite::proxqp::QPSolverOutput::PROXQP_PRIMAL_INFEASIBLE ? ":ProxQP-infeasible"
                          : st == proxsuite::proxqp::QPSolverOutput::PROXQP_SOLVED            ? ":ProxQP-solved"
                                                                                              : ":ProxQP-other";
            }
            return o;
          };
  return c;
}

// O1 with elastic recovery: hard solve; on failure, re-solve with soft state constraints.
Controller sqpRecoveryController(const std::string& name, const ocp::NonlinearOcp& hard, const ocp::NonlinearOcp& soft,
                                 ocp::SqpSettings s) {
  auto h = std::make_shared<ocp::SqpSolver>(hard, qp::HpipmMode::Balance, 200, 200, ocp::QpStrategy::ProjectEqualities);
  auto e = std::make_shared<ocp::SqpSolver>(soft, qp::HpipmMode::Balance, 200, 200, ocp::QpStrategy::ProjectEqualities);
  auto xs0 = std::make_shared<std::vector<VectorXd>>(), us0 = std::make_shared<std::vector<VectorXd>>();
  Controller c;
  c.name = name;
  c.solve = [=](const VectorXd& x, std::vector<VectorXd>& xs, std::vector<VectorXd>& us) {
            *xs0 = xs;  // bench bookkeeping (not timed separately; small)
            *us0 = us;
            Out o = fromSqp(h->solve(x, xs, us, s));
            if (o.usable) return o;
            xs = *xs0;
            us = *us0;
            const ocp::SqpResult r = e->solve(x, xs, us, s);
            Out q = fromSqp(r);
            q.us += o.us;
            q.eval_d += o.eval_d;
            q.eval_v += o.eval_v;
            q.eval_us += o.eval_us;
            q.recovered = q.usable;
            q.physically_infeasible = q.usable && r.residuals.max_soft_slack > 1e-6;
            q.status = "recovered:" + q.status;
            return q;
          };
  return c;
}

// gate = true: publish only plans whose inequality and equality violations at the returned iterate
// (from h(x,u), computed inside the solver) are <= 1e-6 -- the same publication condition O1's
// accepted QP implies at the nodes; otherwise the tick counts as rejected (previous input held).
Controller ipmController(const std::string& name, const ocp::NonlinearOcp& p, ocp::IpmSettings s, bool gate = false) {
  auto solver = std::make_shared<ocp::NlpIpmSolver>(p);
  Controller c;
  c.name = name;
  c.solve = [solver, s, gate](const VectorXd& x, std::vector<VectorXd>& xs, std::vector<VectorXd>& us) {
    const ocp::IpmResult r = solver->solve(x, xs, us, s);
    Out o = fromIpm(r);
    o.alpha = r.min_alpha;
    o.alpha_boundary = r.min_alpha_boundary;
    if (gate && o.usable && (r.max_violation > 1e-6 || r.residuals.equality > 1e-6)) {
      o.usable = false;
      o.status = "gated:" + o.status;
    }
    return o;
  };
  c.shift = [solver] { solver->shiftDuals(); };
  c.converge = [solver, s](const VectorXd& x, std::vector<VectorXd>& xs, std::vector<VectorXd>& us) {
    ocp::IpmSettings full = s;
    full.max_iterations = 300;
    full.rti_primal_threshold = full.rti_stationarity_threshold = -1.0;
    return fromIpm(solver->solve(x, xs, us, full));
  };
  return c;
}

ocp::SqpSettings sqpBudget(int iterations, bool adaptive = false) {
  ocp::SqpSettings s;
  s.max_iterations = iterations;
  s.qp.iter_max = 200;
  if (adaptive) {
    s.rti_primal_threshold = 1e-6;
    s.rti_stationarity_threshold = 1e-3;
  }
  return s;
}

ocp::IpmSettings ipmBudget(int iterations, const std::string& mu_policy, bool adaptive = false) {
  ocp::IpmSettings s;
  s.max_iterations = iterations;
  if (mu_policy == "reset") s.reset_barrier = true;
  if (mu_policy == "fixed1e-2") s.mu_initial = s.mu_target = 1e-2;
  if (mu_policy == "fixed1e-4") s.mu_initial = s.mu_target = 1e-4;
  if (adaptive) {
    s.rti_primal_threshold = 1e-6;
    s.rti_stationarity_threshold = 1e-3;
  }
  return s;
}

// ================================ Part P: closed-loop pendulum ====================================
struct Scenario {
  std::string name;
  Eigen::Vector2d x0;
  double kick;
};

void pendulumRun(const Scenario& sc, Controller c, const test::Pendulum& plant_model, const test::PendulumOptions& o) {
  const int ticks = 200;
  const double disturbance = 0.2;
  Eigen::Vector2d x = sc.x0;
  std::vector<VectorXd> xs(static_cast<std::size_t>(o.N + 1), VectorXd(x)), us(static_cast<std::size_t>(o.N), VectorXd::Zero(1));
  std::vector<double> lat, evals;
  double u_applied = 0.0, max_plant_viol = 0.0, max_plan_ineq = 0.0, max_plan_defect = 0.0, max_input_cmd_viol = 0.0, iters = 0.0,
         eval_share = 0.0;
  int rejected = 0, recovered = 0, phys_infeasible = 0;
  std::map<std::string, int> statuses;
  for (int t = 0; t < ticks; ++t) {
    if (t == 20 && sc.kick != 0.0) x(1) += sc.kick;
    const VectorXd xi = x;
    const Out r = c.solve(xi, xs, us);
    lat.push_back(r.us * 1e3);
    evals.push_back(r.eval_d + r.eval_v);
    eval_share += r.us > 0 ? r.eval_us / r.us : 0.0;
    iters += r.iterations;
    ++statuses[r.status];
    if (r.usable) {
      const double u_cmd = us[0](0);
      max_input_cmd_viol = std::max(max_input_cmd_viol, std::abs(u_cmd) - o.u_max);
      u_applied = std::clamp(u_cmd, -o.u_max, o.u_max);  // physical actuator saturation
      const test::OriginalReport rep = test::evaluateOriginal(plant_model, xi, xs, us);
      max_plan_ineq = std::max(max_plan_ineq, rep.inequality);
      max_plan_defect = std::max(max_plan_defect, rep.defect);
      recovered += r.recovered ? 1 : 0;
      phys_infeasible += r.physically_infeasible ? 1 : 0;
    } else {
      ++rejected;  // previous input held (M8 fallback stand-in); guess re-initialized at the measured state
      for (auto& xk : xs) xk = x;
      for (auto& uk : us) uk.setZero();
    }
    for (int i = 0; i < 10; ++i) {
      x = plant_model.rk4(x, u_applied + disturbance, o.dt / 10.0);
      max_plant_viol = std::max({max_plant_viol, -o.wall - std::sin(x(0)), std::abs(x(1)) - o.omega_max});
    }
    if (r.usable) {
      ocp::shiftTrajectory(xs, us);
      c.shift();
    }
  }
  const auto st = hc::bench::summarize(lat);
  const double err = std::abs(std::remainder(x(0) - M_PI, 2.0 * M_PI));
  std::string top;
  int shown = 0;
  for (const auto& [k, v] : statuses) if (shown++ < 3) top += k + ":" + std::to_string(v) + " ";
  std::printf("  %-22s %-24s lat[med %7.1f p95 %7.1f p99 %7.1f max %7.1f] it/tick %5.2f evals/tick %5.2f eval%% %4.1f | "
              "final_err %.3f plant_viol %.1e plan_ineq %.1e plan_defect %.1e u_cmd_viol %.1e | rejected %3d recovered %3d phys_infeas %3d | %s\n",
              sc.name.c_str(), c.name.c_str(), st.median_us, st.p95_us, st.p99_us, st.max_us, iters / ticks, median(evals),
              100.0 * eval_share / ticks, err, std::max(0.0, max_plant_viol), std::max(0.0, max_plan_ineq), max_plan_defect,
              std::max(0.0, max_input_cmd_viol), rejected, recovered, phys_infeasible, top.c_str());
  std::fflush(stdout);
}

void partP() {
  test::PendulumOptions o;
  o.N = 30;
  const test::Pendulum hard(o);
  test::PendulumOptions os = o;
  os.soft_state_constraints = true;
  const test::Pendulum soft(os);
  const test::RelaxedBarrierOcp o3_ocs2(hard, {0.1, 5.0});
  const test::RelaxedBarrierOcp o3_mid(hard, {1e-2, 0.5});
  const test::RelaxedBarrierOcp o3_tight(hard, {1e-3, 0.05});
  std::printf("P  pendulum closed loop: N 30, dt 0.05, 200 ticks, disturbance 0.2 N m; latency in us\n");
  const std::vector<Scenario> scenarios = {{"A disturbance", {M_PI - 0.1, 0.0}, 0.0},
                                           {"B kick 1.5 rad/s", {M_PI - 0.1, 0.0}, 1.5},
                                           {"C unholdable start", {M_PI - 0.4, 0.3}, 0.0}};
  for (const Scenario& sc : scenarios) {
    std::vector<Controller> cs;
    for (int k : {1, 2, 3}) cs.push_back(sqpController("O1 RTI-" + std::to_string(k), hard, sqpBudget(k)));
    cs.push_back(sqpController("O1 adaptive<=5", hard, sqpBudget(5, true)));
    cs.push_back(sqpController("O1 converged", hard, sqpBudget(50)));
    cs.push_back(sqpRecoveryController("O1+rec RTI-1", hard, soft, sqpBudget(1)));
    cs.push_back(sqpRecoveryController("O1+rec adaptive<=5", hard, soft, sqpBudget(5, true)));
    for (const char* mu : {"keep", "reset", "fixed1e-2", "fixed1e-4"}) {
      for (int k : {1, 3}) cs.push_back(ipmController(std::string("O2 RTI-") + std::to_string(k) + " mu " + mu, hard, ipmBudget(k, mu)));
    }
    cs.push_back(ipmController("O2 adaptive<=10 keep", hard, ipmBudget(10, "keep", true)));
    for (const char* mu : {"keep", "fixed1e-4"})
      for (int k : {1, 3, 10})
        cs.push_back(ipmController(std::string("O2 gated RTI-") + std::to_string(k) + " " + mu, hard, ipmBudget(k, mu), true));
    cs.push_back(ipmController("O2 gated converged", hard, ipmBudget(200, "keep"), true));
    cs.push_back(ipmController("O2 converged", hard, ipmBudget(200, "keep")));
    cs.push_back(sqpController("O3 RTI-1 (0.1, 5)", o3_ocs2, sqpBudget(1)));
    cs.push_back(sqpController("O3 RTI-1 (1e-2, 0.5)", o3_mid, sqpBudget(1)));
    cs.push_back(sqpController("O3 RTI-1 (1e-3, 0.05)", o3_tight, sqpBudget(1)));
    cs.push_back(sqpController("O3 converged (1e-2,0.5)", o3_mid, sqpBudget(50)));
    for (const Controller& c : cs) pendulumRun(sc, c, hard, o);
  }
}

// ================================ Part S: synthetic humanoid-shaped ===============================
void partS(int n, int N, bool structured, int ticks, bool moving) {
  test::RandomQpOptions o;
  o.nx = n; o.nu = n; o.N = N; o.seed = 11; o.nbx = 12; o.n_wrench = 12; o.n_cone = 32; o.n_equality = 12;
  o.contact_schedule = true; o.segment = 5; o.gamma = 0.3;
  o.structured_equalities = structured;
  o.wrench_scale = structured ? 100.0 : 1.0;
  const int phases = 2 * o.segment;
  std::vector<test::RandomOcp> ph;
  for (int p = 0; p < phases; ++p) {
    auto op = o;
    op.schedule_phase = p;
    ph.push_back(test::makeRandomOcp(op));
  }
  ocp::OcpQp work = ph[0].qp;
  const test::LinearOcp prob(work, o.gamma, ph[0].M);
  const test::RelaxedBarrierOcp o3_ocs2(prob, {0.1, 5.0});
  const test::RelaxedBarrierOcp o3_tight(prob, {1e-2, 0.1});
  std::printf("%s nx=nu=%d N=%d %s equalities%s, gamma 0.3, %s\n", moving ? "S " : "F ", n, N,
              structured ? "structured" : "dense", structured ? ", wrench inputs x100" : "",
              moving ? "schedule moving by one stage per RTI tick" : "FIXED schedule (phase 0), x_init perturbed 1 % per tick");
  auto setPhase = [&](int p) {
    for (int k = 0; k <= N; ++k) work.stage(k) = ph[static_cast<std::size_t>(p)].qp.stage(k);
    work.x0() = ph[static_cast<std::size_t>(p)].qp.x0();
  };

  struct Opt {
    std::string name;
    Controller cold, rti;  // evaluateOriginal always judges the hard problem `prob`
  };
  std::vector<Opt> opts;
  opts.push_back({"O1", sqpController("O1 cold", prob, sqpBudget(100), 200), sqpController("O1 RTI-1", prob, sqpBudget(1), 200)});
  opts.push_back({"O1a", sqpController("O1 cold", prob, sqpBudget(100), 200), sqpController("O1 adaptive<=4", prob, sqpBudget(4, true), 200)});
  opts.push_back({"O2k", ipmController("O2 cold", prob, ipmBudget(200, "keep")), ipmController("O2 RTI-1 keep", prob, ipmBudget(1, "keep"))});
  opts.push_back({"O2f", ipmController("O2 cold", prob, ipmBudget(200, "fixed1e-4")), ipmController("O2 RTI-1 fixed1e-4", prob, ipmBudget(1, "fixed1e-4"))});
  opts.push_back({"O2a", ipmController("O2 cold", prob, ipmBudget(200, "keep")), ipmController("O2 adaptive<=4 keep", prob, ipmBudget(4, "keep", true))});
  opts.push_back({"O3", sqpController("O3 cold (0.1,5)", o3_ocs2, sqpBudget(100), 200), sqpController("O3 RTI-1 (0.1,5)", o3_ocs2, sqpBudget(1), 200)});
  opts.push_back({"O3t", sqpController("O3 cold (1e-2,0.1)", o3_tight, sqpBudget(100), 200), sqpController("O3 RTI-1 (1e-2,0.1)", o3_tight, sqpBudget(1), 200)});

  std::mt19937 rng(3);
  std::normal_distribution<double> rel(0.0, 0.01), pert(0.0, 0.05);
  for (Opt& op : opts) {
    // ---- cold convergence (phase 0): 5 samples from a perturbed nominal guess --------------------------
    setPhase(0);
    std::vector<double> cold_us, cold_it, cold_ineq;
    std::map<std::string, int> cold_status;
    std::vector<VectorXd> xs, us;
    for (int i = 0; i < 5; ++i) {
      VectorXd x_init = work.x0();
      for (Eigen::Index j = 0; j < x_init.size(); ++j) x_init(j) *= 1.0 + rel(rng);
      xs = ph[0].x_nominal;
      us = ph[0].u_nominal;
      for (auto& v : xs) for (Eigen::Index j = 0; j < v.size(); ++j) v(j) += pert(rng) * (1.0 + std::abs(v(j)));
      for (auto& v : us) for (Eigen::Index j = 0; j < v.size(); ++j) v(j) += pert(rng) * (1.0 + std::abs(v(j)));
      // fresh solver state per cold sample: controllers keep duals, so build a new one each time
      Controller c = op.name.rfind("O2", 0) == 0
                         ? ipmController("cold", prob, ipmBudget(200, op.name == "O2f" ? "fixed1e-4" : "keep"))
                         : op.cold;
      const Out r = c.solve(x_init, xs, us);
      cold_us.push_back(r.us);
      cold_it.push_back(r.iterations);
      ++cold_status[r.status];
      cold_ineq.push_back(test::evaluateOriginal(prob, x_init, xs, us).inequality);
    }
    // ---- warm RTI with a moving schedule ------------------------------------------------------------
    xs = ph[0].x_nominal;
    us = ph[0].u_nominal;
    // Converge at phase 0 with the RTI controller's own solver (O2: slacks/duals converged too).
    const Out init = op.rti.converge(work.x0(), xs, us);
    std::vector<double> lat, evals, eval_share, nlp_p, nlp_s, ineq, eq, defect, alphas, alpha_b;
    std::map<std::string, std::vector<double>> parts;
    int usable = 0, recreated = 0;
    std::map<std::string, int> rti_status;
    for (int t = 0; t < ticks; ++t) {
      const int p = moving ? (t + 1) % phases : 0;
      setPhase(p);
      VectorXd x_init = work.x0();
      for (Eigen::Index j = 0; j < x_init.size(); ++j) x_init(j) *= 1.0 + rel(rng);
      const Out r = op.rti.solve(x_init, xs, us);
      lat.push_back(r.us * 1e3);
      evals.push_back(r.eval_d + r.eval_v);
      eval_share.push_back(r.us > 0 ? r.eval_us / r.us : 0.0);
      ++rti_status[r.status];
      if (r.usable) {
        ++usable;
        if (!std::isnan(r.nlp_primal)) { nlp_p.push_back(r.nlp_primal); nlp_s.push_back(r.nlp_stat); }
        const test::OriginalReport rep = test::evaluateOriginal(prob, x_init, xs, us);
        ineq.push_back(rep.inequality);
        eq.push_back(rep.equality);
        defect.push_back(rep.defect);
      } else {
        xs = ph[static_cast<std::size_t>(p)].x_nominal;
        us = ph[static_cast<std::size_t>(p)].u_nominal;
      }
      recreated += r.recreated ? 1 : 0;
      if (!std::isnan(r.alpha)) { alphas.push_back(r.alpha); alpha_b.push_back(r.alpha_boundary); }
      for (const auto& [k, v] : r.t) parts[k].push_back(v);
    }
    const auto st = hc::bench::summarize(lat);
    std::string cs, rs;
    for (const auto& [k, v] : cold_status) cs += k + ":" + std::to_string(v) + " ";
    for (const auto& [k, v] : rti_status) rs += k + ":" + std::to_string(v) + " ";
    std::printf("  %-26s cold[med %9.1f us, it %5.1f, ineq_viol max %.1e, %s] | RTI lat[med %8.1f p95 %8.1f p99 %8.1f max %8.1f] "
                "evals %4.1f eval%% %4.1f usable %3d/%d recreated %3d | NLP primal med %.1e max %.1e stat med %.1e | "
                "orig ineq med %.1e max %.1e eq max %.1e defect med %.1e max %.1e | init %s | %s\n",
                op.rti.name.c_str(), median(cold_us), median(cold_it), maxOf(cold_ineq), cs.c_str(), st.median_us, st.p95_us,
                st.p99_us, st.max_us, median(evals), 100.0 * median(eval_share), usable, ticks, recreated, median(nlp_p),
                maxOf(nlp_p), median(nlp_s), median(ineq), maxOf(ineq), maxOf(eq), median(defect), maxOf(defect), init.status.c_str(),
                rs.c_str());
    std::printf("    median us per tick:");
    for (const auto& [k, v] : parts) std::printf(" %s %.0f |", k.c_str(), median(v));
    std::printf("\n");
    if (!alphas.empty()) std::printf("    O2 primal step per tick: median %.2e (min %.2e); fraction-to-boundary bound median %.2e\n",
                                     median(alphas), *std::min_element(alphas.begin(), alphas.end()), median(alpha_b));
    std::fflush(stdout);
  }
}

// Cold convergence on the poorly conditioned family (cost weights 10^+-3, state scaling 10^+-1.5),
// x_init perturbed RELATIVELY (the absolute perturbation of M1 made the QPs infeasible).
void partC(int n, int N) {
  test::RandomQpOptions o;
  o.nx = n; o.nu = n; o.N = N; o.nbx = 12; o.n_wrench = 12; o.n_cone = 32; o.n_equality = 12;
  o.contact_schedule = true; o.segment = 5; o.gamma = 0.3; o.cost_condition_exp = 3.0; o.state_scale_exp = 1.5;
  g_proxqp_verdict = false;
  std::printf("C  poorly conditioned cold convergence nx=nu=%d N=%d (8 seeds; no ProxQP verdict)\n", n, N);
  std::map<std::string, std::vector<double>> times, viol;
  std::map<std::string, int> conv;
  std::map<std::string, std::map<std::string, int>> status;
  for (unsigned seed = 1; seed <= 8; ++seed) {
    o.seed = seed;
    const test::RandomOcp rnd = test::makeRandomOcp(o);
    const test::LinearOcp p(rnd.qp, o.gamma, rnd.M);
    const test::RelaxedBarrierOcp p3(p, {1e-2, 0.1});
    std::vector<Controller> cs = {sqpController("O1", p, sqpBudget(100), 200), ipmController("O2", p, ipmBudget(200, "keep")),
                                  sqpController("O3 (1e-2,0.1)", p3, sqpBudget(100), 200)};
    for (Controller& c : cs) {
      std::vector<VectorXd> xs = rnd.x_nominal, us = rnd.u_nominal;
      const Out r = c.solve(rnd.qp.x0(), xs, us);
      times[c.name].push_back(r.us);
      viol[c.name].push_back(test::evaluateOriginal(p, rnd.qp.x0(), xs, us).maxPrimal());
      conv[c.name] += r.status.rfind("Converged", 0) == 0 ? 1 : 0;
      ++status[c.name][r.status];
    }
  }
  for (const auto& [name, t] : times)
  {
    std::string st;
    for (const auto& [k, v] : status[name]) st += k + ":" + std::to_string(v) + " ";
    std::printf("  %-16s converged %d/8 | med %9.1f us | original max primal violation max %.1e | %s\n", name.c_str(), conv[name],
                median(t), maxOf(viol[name]), st.c_str());
  }
  std::fflush(stdout);
}

}  // namespace

int main(int argc, char** argv) {
  const int cpu = argc > 1 ? std::atoi(argv[1]) : 2;
  const std::string parts = argc > 2 ? argv[2] : "PSC";
  const int ticks = argc > 3 ? std::atoi(argv[3]) : 100;
  pinToCpu(cpu);
  std::printf("# bench_m1_options: CPU %d, compiler %s; O3 is a REFERENCE (relaxed barriers do not enforce inequalities)\n",
              cpu, __VERSION__);
  if (parts.find('P') != std::string::npos) partP();
  const std::string only = argc > 4 ? argv[4] : "";  // e.g. "24:25:s" (n:N:d|s) to run one S configuration
  if (parts.find('S') != std::string::npos)
    for (bool structured : {false, true})
      for (int n : {24, 35})
        for (int N : {25, 50})
          if (only.empty() || only.find(std::to_string(n) + ":" + std::to_string(N) + (structured ? ":s" : ":d")) != std::string::npos)
            partS(n, N, structured, ticks, true);
  if (parts.find('F') != std::string::npos)
    for (bool structured : {false, true})
      for (int n : {24, 35})
        for (int N : {25, 50})
          if (only.empty() || only.find(std::to_string(n) + ":" + std::to_string(N) + (structured ? ":s" : ":d")) != std::string::npos)
            partS(n, N, structured, ticks, false);
  if (parts.find('C') != std::string::npos) partC(24, 25);
  return 0;
}
