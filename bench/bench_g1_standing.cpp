// G1 standing comparison (docs/DECISIONS.md D-020): O1 (SQP + projected HPIPM), O2 (experimental NLP
// interior point), O3 (relaxed-barrier reference) on the minimal G1 kinematic-centroidal problem.
// Plant: the centroidal model itself with 10 Euler substeps (D-019 deviation 2). One publication gate
// in physical units for all options; rejected ticks apply the previous plan's shifted input.
// Usage: bench_g1_standing [cpu] [parts: C Q P T R]
#include "model/robot_model.hpp"
#include "mpc/centroidal_ocp.hpp"
#include "ocp/nlp_ipm_solver.hpp"
#include "ocp/sqp_solver.hpp"
#include "support/malloc_counter.hpp"
#include "support/problems/relaxed_barrier.hpp"
#include "timing.hpp"

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/multibody/data.hpp>

#include <pthread.h>
#include <sched.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace hc;
using Eigen::VectorXd;
using model::Side;

namespace {

using Clock = std::chrono::steady_clock;
double usSince(Clock::time_point t) { return std::chrono::duration<double, std::micro>(Clock::now() - t).count(); }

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

const std::string kUrdf = std::string(HC_ROBOTS_DIR) + "/g1_23dof/g1_23dof_rev_1_0.urdf";
constexpr double kDt = 0.02;
constexpr int kN = 25;

// ---------------------------------------------------------------- world, schedule, references --------
struct World {
  model::RobotModel robot{kUrdf};
  VectorXd q_stand, x_stand, x_ss, u_ds, u_ss;  // references
  pinocchio::SE3 anchor[2];
  double mg = 0.0;
  World() {
    q_stand = robot.standingConfiguration();
    x_stand = mpc::CentroidalOcp::stateFromConfiguration(q_stand);
    mg = robot.mass() * 9.81;
    pinocchio::Data d(robot.model());
    pinocchio::framesForwardKinematics(robot.model(), d, q_stand);
    for (int i = 0; i < 2; ++i) anchor[i] = d.oMf[robot.soleFrame(static_cast<Side>(i))];
    const Eigen::Vector3d c = pinocchio::centerOfMass(robot.model(), d, q_stand);
    // Single support on the right foot: CoM over the right sole (base-y shifted), m g, zero torque.
    x_ss = x_stand;
    x_ss(6 + 1) += anchor[1].translation().y() - c.y();
    u_ss = VectorXd::Zero(35);
    u_ss(8) = mg;
    mpc::CentroidalSettings s1;
    s1.N = 1;
    const mpc::CentroidalOcp tmp(robot, s1);
    u_ds = tmp.gravityCompensation(x_stand);
  }
};

struct Mode { bool left, right; };
Mode modeAt(double t, bool transition) {
  if (!transition) return {true, true};
  if (t >= 1.0 - 1e-9 && t < 1.4 - 1e-9) return {false, true};
  return {true, true};
}

void configureStage(mpc::CentroidalOcp& ocp, const World& w, int k, double t, bool transition) {
  const Mode m = modeAt(t, transition);
  ocp.setStance(k, m.left, m.right);
  const double tau = t - 1.0;
  const bool swing = !m.left;
  ocp.setSwingReference(k, Side::Left, swing ? 0.03 * std::sin(M_PI * tau / 0.4) : 0.0,
                        swing ? 0.03 * M_PI / 0.4 * std::cos(M_PI * tau / 0.4) : 0.0);
  ocp.setStateReference(k, swing ? w.x_ss : w.x_stand);
  if (k < kN) ocp.setInputReference(k, swing ? w.u_ss : w.u_ds);
}

std::unique_ptr<mpc::CentroidalOcp> makeOcp(const World& w, double mu = 0.6) {
  mpc::CentroidalSettings s;
  s.N = kN;
  s.dt = kDt;
  s.mu = mu;
  auto ocp = std::make_unique<mpc::CentroidalOcp>(w.robot, s);
  ocp->setAnchor(Side::Left, w.anchor[0]);
  ocp->setAnchor(Side::Right, w.anchor[1]);
  ocp->setStateReference(w.x_stand);
  return ocp;
}

// ---------------------------------------------------------------- controllers --------------------------
struct Out {
  bool usable = false;
  std::string status;
  int iterations = 0;
  double us = 0.0, stat = std::nan(""), primal = std::nan("");
  std::map<std::string, double> t;
};

struct Controller {
  std::string name;
  std::function<Out(const VectorXd&, std::vector<VectorXd>&, std::vector<VectorXd>&, int budget)> solve;
  std::function<void()> shift = [] {};
};

Out fromSqp(const ocp::SqpResult& r) {
  Out o;
  o.usable = r.status == ocp::SqpStatus::Converged || r.status == ocp::SqpStatus::IterationLimit;
  o.status = ocp::toString(r.status);
  o.iterations = r.iterations;
  o.us = r.time_total_us;
  o.stat = r.residuals.stationarity;
  o.primal = r.residuals.maxPrimal();
  const auto& t = r.timings;
  o.t = {{"eval", t.evaluate_derivatives + t.evaluate_values}, {"linearize", t.linearize}, {"project", t.qp_project + t.qp_recreate},
         {"hpipm", t.qp_solve}, {"pack+recover", t.qp_pack + t.qp_recover + t.qp_unpack}, {"checks", t.qp_check + t.residuals},
         {"line_search", t.line_search}};
  return o;
}
Out fromIpm(const ocp::IpmResult& r) {
  Out o;
  o.usable = r.status == ocp::IpmStatus::Converged || r.status == ocp::IpmStatus::IterationLimit;
  o.status = ocp::toString(r.status);
  o.iterations = r.iterations;
  o.us = r.time_total_us;
  o.stat = r.residuals.stationarity;
  o.primal = r.residuals.maxPrimal();
  const auto& t = r.timings;
  o.t = {{"eval", t.evaluate_derivatives + t.evaluate_values}, {"linearize", t.linearize}, {"condense", t.condense},
         {"project", t.qp_project}, {"hpipm", t.qp_solve}, {"pack+recover", t.qp_pack + t.qp_recover},
         {"checks", t.qp_check + t.residuals + t.step}, {"line_search", t.line_search}};
  return o;
}

Controller sqpController(const std::string& name, const ocp::NonlinearOcp& p, bool adaptive = false) {
  auto solver = std::make_shared<ocp::SqpSolver>(p, qp::HpipmMode::Balance, 200, 100, ocp::QpStrategy::ProjectEqualities);
  Controller c;
  c.name = name;
  c.solve = [solver, adaptive](const VectorXd& x, std::vector<VectorXd>& xs, std::vector<VectorXd>& us, int budget) {
    ocp::SqpSettings s;
    s.max_iterations = budget;
    s.qp.iter_max = 100;
    if (adaptive) {
      s.rti_primal_threshold = 1e-6;
      s.rti_stationarity_threshold = 1e-3;
    }
    return fromSqp(solver->solve(x, xs, us, s));
  };
  return c;
}

Controller ipmController(const std::string& name, const ocp::NonlinearOcp& p) {
  auto solver = std::make_shared<ocp::NlpIpmSolver>(p, 400);
  Controller c;
  c.name = name;
  c.solve = [solver](const VectorXd& x, std::vector<VectorXd>& xs, std::vector<VectorXd>& us, int budget) {
    ocp::IpmSettings s;
    s.max_iterations = budget;
    return fromIpm(solver->solve(x, xs, us, s));
  };
  c.shift = [solver] { solver->shiftDuals(); };
  return c;
}

// O3 parameters per row group from wb_humanoid_mpc G1 centroidal task.info (D-020), delta / (m g) on
// the scaled cone rows; scale multiplies every mu_b (sweep).
test::RelaxedBarrierSettings o3Settings(double mg, double scale) {
  test::RelaxedBarrierSettings s(0.1, 5.0);
  s.per_row = [mg, scale](int, char kind, int row, double& mu, double& delta) {
    if (kind == 'g' && row < 32) {
      const bool friction = row % 16 < 4;
      mu = scale * (friction ? 0.2 : 0.6);
      delta = (friction ? 5.0 : 0.03) / mg;
      return true;
    }
    mu = scale * 1200.0;  // joint position and velocity limits
    delta = 0.1;
    return true;
  };
  return s;
}

// ---------------------------------------------------------------- the judge (physical units) ------------
struct Gate {
  bool pass = true;
  std::string reason;
  double cop_margin_mm = 1e9, friction_use = 0.0, cone_violation = 0.0, swing_wrench = 0.0;
  double sole_vel_lin = 0.0, sole_vel_ang = 0.0, joint_limit_violation = 0.0, joint_vel_violation = 0.0;
  int unloaded_stance = 0;
};

void wrenchMetrics(const mpc::CentroidalOcp& ocp, int k, const VectorXd& u, Gate& g) {
  const double mu = ocp.settings().mu, X = ocp.settings().sole_half_x, Y = ocp.settings().sole_half_y;
  for (int i = 0; i < 2; ++i) {
    const Eigen::Vector3d f = u.segment<3>(6 * i), tq = u.segment<3>(6 * i + 3);
    if (!ocp.stance(k, static_cast<Side>(i))) {
      g.swing_wrench = std::max({g.swing_wrench, f.lpNorm<Eigen::Infinity>(), tq.lpNorm<Eigen::Infinity>()});
      continue;
    }
    const Eigen::Matrix3d RA = ocp.anchor(static_cast<Side>(i)).rotation();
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

Gate judge(const mpc::CentroidalOcp& ocp, const VectorXd& x_init, const std::vector<VectorXd>& xs,
           const std::vector<VectorXd>& us) {
  Gate g;
  const auto& L = ocp.robot().limits();
  for (int k = 0; k < 3; ++k) {
    wrenchMetrics(ocp, k, us[static_cast<std::size_t>(k)], g);
    const VectorXd qj = xs[static_cast<std::size_t>(k)].tail(23);
    g.joint_limit_violation = std::max({g.joint_limit_violation, (L.q_min - qj).maxCoeff(), (qj - L.q_max).maxCoeff()});
    g.joint_vel_violation =
        std::max(g.joint_vel_violation, (us[static_cast<std::size_t>(k)].tail(23).cwiseAbs() - L.v_max).maxCoeff());
  }
  const auto ss = ocp.soleState(x_init, us[0]);
  for (int i = 0; i < 2; ++i) {
    if (!ocp.stance(0, static_cast<Side>(i))) continue;
    g.sole_vel_lin = std::max(g.sole_vel_lin, ss.velocity[i].head<3>().norm());
    g.sole_vel_ang = std::max(g.sole_vel_ang, ss.velocity[i].tail<3>().norm());
  }
  auto fail = [&](bool bad, const char* why) {
    if (bad && g.pass) { g.pass = false; g.reason = why; }
  };
  fail(g.cone_violation > 1.0, "cone");
  fail(g.friction_use > 1.0, "friction");
  fail(g.swing_wrench > 1.0, "swing_wrench");
  fail(g.sole_vel_lin > 0.01 || g.sole_vel_ang > 0.05, "sole_velocity");
  fail(g.joint_limit_violation > 1e-3, "joint_limit");
  fail(g.joint_vel_violation > 1e-3, "joint_velocity");
  return g;
}

struct Defects {  // max over the horizon, physical units
  double hlin = 0, hang = 0, pos_mm = 0, ori_mrad = 0, joint_mrad = 0;
};
Defects planDefects(const mpc::CentroidalOcp& ocp, const std::vector<VectorXd>& xs, const std::vector<VectorXd>& us, int upto) {
  Defects d;
  ocp::StageEvaluation e;
  VectorXd dx(35);
  for (int k = 0; k < upto; ++k) {
    e.allocate(ocp.structure(k), 36, 35);
    ocp.evaluate(k, xs[static_cast<std::size_t>(k)], us[static_cast<std::size_t>(k)], false, e);
    ocp.difference(k + 1, xs[static_cast<std::size_t>(k + 1)], e.f, dx);
    d.hlin = std::max(d.hlin, dx.segment<3>(0).norm());
    d.hang = std::max(d.hang, dx.segment<3>(3).norm());
    d.pos_mm = std::max(d.pos_mm, 1e3 * dx.segment<3>(6).norm());
    d.ori_mrad = std::max(d.ori_mrad, 1e3 * dx.segment<3>(9).norm());
    d.joint_mrad = std::max(d.joint_mrad, 1e3 * dx.tail(23).lpNorm<Eigen::Infinity>());
  }
  return d;
}

// ---------------------------------------------------------------- closed loop -----------------------------
struct Scenario {
  std::string name;
  int ticks;
  bool transition;
  double push_x, push_y;  // CoM velocity impulse at t = 0.2 s
};

struct RunResult {
  std::vector<double> lat, iters, allocs, com_x, com_y;
  std::map<std::string, std::vector<double>> phases;
  std::map<std::string, int> reject_reasons, status;
  int rejected = 0, rejected_transition = 0;
  std::vector<double> lat_transition;
  Defects def3, defN;
  double min_cop_margin = 1e9, max_friction = 0, max_drift_mm = 0, max_sole_vel_mms = 0, max_drift_after_td_mm = 0;
  double min_joint_margin = 1e9, max_com_dev_mm = 0;
  int unloaded = 0;
};

RunResult closedLoop(const World& w, const Scenario& sc, const std::string& option, int budget, double o3_scale = 1.0) {
  auto ocp = makeOcp(w);
  std::unique_ptr<test::RelaxedBarrierOcp> o3;
  Controller c;
  if (option == "O1") c = sqpController("O1", *ocp, budget < 0);
  else if (option == "O2") c = ipmController("O2", *ocp);
  else {
    o3 = std::make_unique<test::RelaxedBarrierOcp>(*ocp, o3Settings(w.mg, o3_scale));
    c = sqpController("O3", *o3);
  }
  const int its = budget < 0 ? 4 : budget;
  mpc::CentroidalSettings ps;
  ps.N = 1;
  ps.dt = kDt / 10.0;
  mpc::CentroidalOcp plant(w.robot, ps);
  ocp::StageEvaluation pe;
  pe.allocate(plant.structure(0), 36, 35);

  for (int k = 0; k <= kN; ++k) configureStage(*ocp, w, k, k * kDt, sc.transition);
  std::vector<VectorXd> xs(kN + 1, w.x_stand), us(kN);
  for (int k = 0; k < kN; ++k) us[static_cast<std::size_t>(k)] = ocp->inputReference(k);
  std::vector<Mode> guess_mode(kN + 1);
  for (int k = 0; k <= kN; ++k) guess_mode[static_cast<std::size_t>(k)] = modeAt(k * kDt, sc.transition);
  VectorXd x = w.x_stand;
  // Initialization (not timed): converge from the reference trajectory with the option's own solver.
  c.solve(x, xs, us, option == "O2" ? 300 : 50);
  std::vector<VectorXd> prev_us = us;
  RunResult res;
  for (int tick = 0; tick < sc.ticks; ++tick) {
    const double t = tick * kDt;
    if (tick == 10) { x(0) += sc.push_x; x(1) += sc.push_y; }
    for (int k = 0; k <= kN; ++k) {
      configureStage(*ocp, w, k, t + k * kDt, sc.transition);
      const Mode m = modeAt(t + k * kDt, sc.transition);
      Mode& g = guess_mode[static_cast<std::size_t>(k)];
      if (k < kN && (m.left != g.left || m.right != g.right)) us[static_cast<std::size_t>(k)].head(12) = ocp->inputReference(k).head(12);
      g = m;
    }
    test::startCountingAllocations();
    const Out r = c.solve(x, xs, us, its);
    res.allocs.push_back(static_cast<double>(test::stopCountingAllocations()));
    res.lat.push_back(r.us * 1e3);
    res.iters.push_back(r.iterations);
    ++res.status[r.status];
    for (const auto& [k2, v] : r.t) res.phases[k2].push_back(v);
    const bool in_transition = sc.transition && t > 0.5 && t < 1.6;
    if (in_transition) res.lat_transition.push_back(r.us * 1e3);
    Gate g = judge(*ocp, x, xs, us);
    if (!r.usable) { g.pass = false; g.reason = "solver:" + r.status; }
    VectorXd u_apply;
    if (g.pass) {
      u_apply = us[0];
      const Defects d3 = planDefects(*ocp, xs, us, 3), dN = planDefects(*ocp, xs, us, kN);
      res.def3.hlin = std::max(res.def3.hlin, d3.hlin); res.def3.pos_mm = std::max(res.def3.pos_mm, d3.pos_mm);
      res.def3.ori_mrad = std::max(res.def3.ori_mrad, d3.ori_mrad); res.def3.joint_mrad = std::max(res.def3.joint_mrad, d3.joint_mrad);
      res.def3.hang = std::max(res.def3.hang, d3.hang);
      res.defN.hlin = std::max(res.defN.hlin, dN.hlin); res.defN.pos_mm = std::max(res.defN.pos_mm, dN.pos_mm);
      res.defN.ori_mrad = std::max(res.defN.ori_mrad, dN.ori_mrad); res.defN.joint_mrad = std::max(res.defN.joint_mrad, dN.joint_mrad);
      res.defN.hang = std::max(res.defN.hang, dN.hang);
      prev_us = us;
    } else {
      ++res.rejected;
      if (in_transition) ++res.rejected_transition;
      ++res.reject_reasons[g.reason];
      u_apply = prev_us[1];  // previous published plan, shifted by one stage
      for (std::size_t k = 0; k + 1 < prev_us.size(); ++k) prev_us[k] = prev_us[k + 1];
      xs.assign(kN + 1, x);  // re-seed the guess at the measured state
      for (int k = 0; k < kN; ++k) us[static_cast<std::size_t>(k)] = ocp->inputReference(k);
    }
    Gate applied;
    wrenchMetrics(*ocp, 0, u_apply, applied);
    res.min_cop_margin = std::min(res.min_cop_margin, applied.cop_margin_mm);
    res.unloaded += applied.unloaded_stance;
    res.max_friction = std::max(res.max_friction, applied.friction_use);
    // Plant: 10 substeps with u_apply held.
    for (int s = 0; s < 10; ++s) {
      plant.evaluate(0, x, u_apply, false, pe);
      x = pe.f;
    }
    const auto ss = ocp->soleState(x, u_apply);
    const Mode now = modeAt(t + kDt, sc.transition);
    for (int i = 0; i < 2; ++i) {
      if (!(i == 0 ? now.left : now.right)) continue;
      const double drift = 1e3 * (ss.pose[i].translation() - w.anchor[i].translation()).norm();
      res.max_drift_mm = std::max(res.max_drift_mm, drift);
      res.max_sole_vel_mms = std::max(res.max_sole_vel_mms, 1e3 * ss.velocity[i].head<3>().norm());
      if (i == 0 && sc.transition && t >= 1.4 && t < 1.6) res.max_drift_after_td_mm = std::max(res.max_drift_after_td_mm, drift);
    }
    const VectorXd qj = x.tail(23);
    const auto& L = w.robot.limits();
    res.min_joint_margin = std::min(res.min_joint_margin, std::min((qj - L.q_min).minCoeff(), (L.q_max - qj).minCoeff()));
    res.com_x.push_back(ss.com.x());
    res.com_y.push_back(ss.com.y());
    if (g.pass) {
      ocp::shiftTrajectory(xs, us);
      c.shift();
      for (int k = 0; k < kN; ++k) guess_mode[static_cast<std::size_t>(k)] = guess_mode[static_cast<std::size_t>(k + 1)];
    }
  }
  return res;
}

void printRun(const Scenario& sc, const std::string& name, const RunResult& r, const RunResult* ref) {
  const auto st = hc::bench::summarize([&] { std::vector<double> v; for (double x : r.lat) v.push_back(x); return v; }());
  double dev = 0.0;
  if (ref)
    for (std::size_t i = 0; i < std::min(r.com_x.size(), ref->com_x.size()); ++i)
      dev = std::max(dev, 1e3 * std::hypot(r.com_x[i] - ref->com_x[i], r.com_y[i] - ref->com_y[i]));
  std::string rr;
  for (const auto& [k, v] : r.reject_reasons) rr += k + ":" + std::to_string(v) + " ";
  std::printf("  %-22s %-18s lat[med %7.0f p95 %7.0f p99 %7.0f max %7.0f] it %4.1f alloc %4.0f | rej %3d (trans %d) %s| "
              "defect h %.1e m/s pos %.2f mm ori %.2f mrad q %.2f mrad (stages 0-2: pos %.2f mm q %.2f mrad) | CoP margin min %.1f mm "
              "friction max %.2f unloaded-stance ticks %d | drift max %.2f mm (after TD %.2f) sole vel max %.1f mm/s | q margin min %.3f rad | CoM dev vs ref %.1f mm\n",
              sc.name.c_str(), name.c_str(), st.median_us, st.p95_us, st.p99_us, st.max_us, median(r.iters), maxOf(r.allocs),
              r.rejected, r.rejected_transition, rr.c_str(), r.defN.hlin, r.defN.pos_mm, r.defN.ori_mrad, r.defN.joint_mrad,
              r.def3.pos_mm, r.def3.joint_mrad, r.min_cop_margin, r.max_friction, r.unloaded, r.max_drift_mm, r.max_drift_after_td_mm,
              r.max_sole_vel_mms, r.min_joint_margin, dev);
  if (!r.lat_transition.empty()) {
    const auto tt = hc::bench::summarize(r.lat_transition);
    std::printf("      transition window latency: med %.0f p99 %.0f max %.0f us\n", tt.median_us, tt.p99_us, tt.max_us);
  }
  std::printf("      median us per tick:");
  for (const auto& [k, v] : r.phases) std::printf(" %s %.0f |", k.c_str(), median(v));
  std::printf("\n");
  std::fflush(stdout);
}

void closedLoopPart(const World& w, const std::vector<Scenario>& scenarios) {
  struct Opt { std::string name, option; int budget; double scale; };
  const std::vector<Opt> opts = {{"O1 converged (ref)", "O1", 50, 1}, {"O1 RTI-1", "O1", 1, 1}, {"O1 RTI-2", "O1", 2, 1},
                                 {"O1 adaptive<=4", "O1", -1, 1}, {"O2 1 it", "O2", 1, 1}, {"O2 3 it", "O2", 3, 1},
                                 {"O2 10 it", "O2", 10, 1}, {"O3 RTI-1", "O3", 1, 1}, {"O3 RTI-1 mu_b x0.1", "O3", 1, 0.1}};
  for (const Scenario& sc : scenarios) {
    std::printf("%s (%d ticks)\n", sc.name.c_str(), sc.ticks);
    RunResult ref;
    for (const Opt& o : opts) {
      const RunResult r = closedLoop(w, sc, o.option, o.budget, o.scale);
      if (o.name == "O1 converged (ref)") ref = r;
      printRun(sc, o.name, r, o.name == "O1 converged (ref)" ? nullptr : &ref);
    }
  }
}

// ---------------------------------------------------------------- cold start -----------------------------
void coldStart(const World& w) {
  std::printf("C  cold start: base offset (2, 1) cm, CoM velocity 0.1 m/s, guess = standing reference\n");
  for (const std::string option : {"O1", "O2", "O3"}) {
    auto ocp = makeOcp(w);
    for (int k = 0; k <= kN; ++k) configureStage(*ocp, w, k, 0.0, false);
    std::unique_ptr<test::RelaxedBarrierOcp> o3;
    Controller c = option == "O1" ? sqpController("O1", *ocp) : option == "O2" ? ipmController("O2", *ocp) : Controller{};
    if (option == "O3") {
      o3 = std::make_unique<test::RelaxedBarrierOcp>(*ocp, o3Settings(w.mg, 1.0));
      c = sqpController("O3", *o3);
    }
    VectorXd x = w.x_stand;
    x(6) += 0.02;
    x(7) += 0.01;
    x(0) = 0.1;
    // The base offset moves the whole configuration, feet included: anchor the soles where they are
    // (otherwise the stabilized stance rows command a 0.2 m/s corrective sole velocity; first run).
    {
      pinocchio::Data d(w.robot.model());
      pinocchio::framesForwardKinematics(w.robot.model(), d, x.tail(30));
      ocp->setAnchor(Side::Left, d.oMf[w.robot.soleFrame(Side::Left)]);
      ocp->setAnchor(Side::Right, d.oMf[w.robot.soleFrame(Side::Right)]);
    }
    std::vector<VectorXd> xs(kN + 1, w.x_stand), us(kN, w.u_ds);
    const Out r = c.solve(x, xs, us, option == "O2" ? 300 : 100);
    const Gate g = judge(*ocp, x, xs, us);
    {  // diagnostic: stance rows of stage 0 at (x_init, u0) versus the judge's sole velocity
      ocp::StageEvaluation e0;
      e0.allocate(ocp->structure(0), 36, 35);
      ocp->evaluate(0, x, us[0], false, e0);
      const auto ss = ocp->soleState(x, us[0]);
      std::printf("    diag: stance rows |g| %.2e (L) %.2e (R) | sole vel L %.3e R %.3e | xs0-x %.2e\n",
                  e0.g.segment<6>(32).norm(), e0.g.segment<6>(38).norm(), ss.velocity[0].norm(), ss.velocity[1].norm(),
                  (xs[0] - x).norm());
    }
    const Defects d = planDefects(*ocp, xs, us, kN);
    std::printf("  %-3s status %-15s it %3d time %8.1f ms (NLP stat %.1e primal %.1e) | gate %s %s | defect h %.1e pos %.3f mm q %.3f mrad | CoP margin %.1f mm "
                "friction %.2f | cone viol %.2e\n",
                option.c_str(), r.status.c_str(), r.iterations, r.us * 1e-3, r.stat, r.primal, g.pass ? "pass" : "FAIL", g.reason.c_str(), d.hlin,
                d.pos_mm, d.joint_mrad, g.cop_margin_mm, g.friction_use, g.cone_violation);
  }
  std::fflush(stdout);
}

// ---------------------------------------------------------------- parallel evaluation -----------------------
// Persistent spin-waiting pool (bench only): measures the attainable speedup of evaluating all stages
// with derivatives on 1, 2, 4 P-cores (each stage owns its pinocchio::Data).
void parallelEvaluation(const World& w) {
  auto ocp = makeOcp(w);
  for (int k = 0; k <= kN; ++k) configureStage(*ocp, w, k, 0.0, false);
  std::vector<VectorXd> xs(kN + 1, w.x_stand), us(kN, w.u_ds);
  std::vector<ocp::StageEvaluation> ev(kN + 1);
  for (int k = 0; k <= kN; ++k) ev[static_cast<std::size_t>(k)].allocate(ocp->structure(k), 36, 35);
  std::printf("E  evaluation of all %d stages with derivatives (Pinocchio), threads on distinct P-cores\n", kN + 1);
  double serial = 0.0;
  for (int nt : {1, 2, 4}) {
    std::atomic<int> generation{0}, done{0};
    std::atomic<bool> stop{false};
    std::vector<std::thread> pool;
    auto work = [&](int id) {
      for (int k = id; k <= kN; k += nt) {
        const auto ks = static_cast<std::size_t>(k);
        ocp->evaluate(k, xs[ks], k < kN ? us[ks] : VectorXd(), true, ev[ks]);
      }
    };
    for (int id = 1; id < nt; ++id)
      pool.emplace_back([&, id] {
        pinToCpu(2 + id);
        int seen = 0;
        while (!stop.load(std::memory_order_acquire)) {
          const int gnow = generation.load(std::memory_order_acquire);
          if (gnow == seen) continue;
          seen = gnow;
          work(id);
          done.fetch_add(1, std::memory_order_acq_rel);
        }
      });
    std::vector<double> t;
    for (int rep = 0; rep < 300; ++rep) {
      const auto t0 = Clock::now();
      done.store(0);
      generation.fetch_add(1, std::memory_order_acq_rel);
      work(0);
      while (done.load(std::memory_order_acquire) < nt - 1) {}
      t.push_back(usSince(t0));
    }
    stop.store(true);
    for (auto& th : pool) th.join();
    const double m = median(t);
    if (nt == 1) serial = m;
    std::printf("  %d thread(s): median %.0f us (speedup %.2fx)\n", nt, m, serial / m);
  }
  std::fflush(stdout);
}

}  // namespace

int main(int argc, char** argv) {
  const int cpu = argc > 1 ? std::atoi(argv[1]) : 2;
  const std::string parts = argc > 2 ? argv[2] : "CQPTE";
  pinToCpu(cpu);
  const World w;
  std::printf("# bench_g1_standing: CPU %d, compiler %s; G1 rev_1_0 m = %.2f kg, N = %d, dt = %.2f s, mu = 0.6; plant = centroidal model\n",
              cpu, __VERSION__, w.robot.mass(), kN, kDt);
  if (parts.find('C') != std::string::npos) coldStart(w);
  std::vector<Scenario> sc;
  if (parts.find('Q') != std::string::npos) sc.push_back({"Q quiet standing", 100, false, 0, 0});
  if (parts.find('P') != std::string::npos) {
    sc.push_back({"P push x +0.3 m/s", 150, false, 0.3, 0});
    sc.push_back({"P push x +0.6 m/s", 150, false, 0.6, 0});
    sc.push_back({"P push y +0.3 m/s", 150, false, 0, 0.3});
  }
  if (parts.find('T') != std::string::npos) sc.push_back({"T left-foot step-in-place", 125, true, 0, 0});
  if (!sc.empty()) closedLoopPart(w, sc);
  if (parts.find('E') != std::string::npos) parallelEvaluation(w);
  return 0;
}
