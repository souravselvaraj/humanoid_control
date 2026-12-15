// g1_sim: launch the G1 in MuJoCo headless (no ROS, no Python).
//   g1_sim [--config FILE] [--controller pd|wbc] [--demo stand|squat|shift_x|shift_y|arms|single_leg|step]
//          [--wbc-config FILE] [--mode hierarchical|weighted] [--backend hpipm|proxqp] [--duration S]
//          [--log FILE] [--log-every N] [--csv FILE] [--push T0 DURATION FX FY FZ]  (pelvis CoM force, world, N)
//          [--set section.key=value ...]   (override WBC configuration keys; printed in the header)
// The WBC runs on GROUND-TRUTH state (labelled in the output) until the estimator exists (M5). Prints the
// plant configuration, a run summary and the real-time factor; --csv writes per-tick telemetry; the replay
// log (--log) can be rendered with tools/replay.py.
#include "humanoid_common/config.hpp"
#include "humanoid_controllers/control_loop.hpp"
#include "humanoid_controllers/wbc_demo_controller.hpp"
#include "wbc_shadow.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mujoco/simulator.hpp"
#include "estimation_eval.hpp"
#include "wbc_diag.hpp"
#include "safety_app.hpp"
#include "sim_config.hpp"

#include <Eigen/Geometry>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

using namespace hc;

// D-054 diagnostics: per level, the free dimension left after it and its weighted residual ("a/b/c").
std::string levelDof(const wbc::WbcOutput& out) {
  std::string s;
  for (const auto& l : out.lex.levels) s += (s.empty() ? "" : "/") + std::to_string(l.dof_after);
  return s;
}
std::string levelRes(const wbc::WbcOutput& out) {
  std::string s;
  char b[32];
  for (const auto& l : out.lex.levels) {
    std::snprintf(b, sizeof b, "%s%.3g", s.empty() ? "" : "/", l.residual);
    s += b;
  }
  return s;
}

int main(int argc, char** argv) {
  std::string config_path = std::string(HC_G1_CONFIG_DIR) + "/simulation.conf", controller = "pd", log_path, csv_path, demo = "stand";
  std::string wbc_config = std::string(HC_G1_CONFIG_DIR) + "/wbc.conf", mode_override, backend_override, estimator = "none";
  bool use_safety = true;
  double inject_fail = -1.0;  // fault injection: the controller reports failure from this time [s]
  std::vector<std::string> overrides;  // --set section.key=value (WBC configuration), printed in the header
  std::vector<std::string> shadow_specs;
  std::string shadow_csv;
  int shadow_gains = 0;
  double duration = 5.0;
  int log_every = 10;
  double push[5] = {-1, 0, 0, 0, 0};
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) throw std::runtime_error("missing value after " + a);
      return argv[++i];
    };
    if (a == "--config") config_path = next();
    else if (a == "--controller") controller = next();
    else if (a == "--duration") duration = std::stod(next());
    else if (a == "--log") log_path = next();
    else if (a == "--log-every") log_every = std::stoi(next());
    else if (a == "--push") for (double& p : push) p = std::stod(next());
    else if (a == "--demo") demo = next();
    else if (a == "--wbc-config") wbc_config = next();
    else if (a == "--mode") mode_override = next();
    else if (a == "--backend") backend_override = next();
    else if (a == "--csv") csv_path = next();
    else if (a == "--set") overrides.push_back(next());
    else if (a == "--shadow") shadow_specs.push_back(next());  // D-061: NAME=CONFIG[,key=value...] on the same states (repeatable)
    else if (a == "--shadow-csv") shadow_csv = next();         // prefix of one CSV per shadow
    else if (a == "--shadow-gains") shadow_gains = std::stoi(next());  // every N ticks: d tau / d (CoM acceleration reference)
    else if (a == "--estimator") estimator = next();
    else if (a == "--no-safety") use_safety = false;
    else if (a == "--inject-controller-failure") inject_fail = std::stod(next());
    else {
      std::fprintf(stderr, "usage: g1_sim [--config FILE] [--controller pd|wbc] [--demo NAME] [--wbc-config FILE] [--mode M] [--backend B] "
                           "[--duration S] [--log FILE] [--log-every N] [--csv FILE] [--push T0 DURATION FX FY FZ]\n");
      return 2;
    }
  }
  common::Config cfg = common::Config::fromFile(config_path);
  // --set keys of the plant configuration ([simulation], [standing], [robot], [pd]) go to it; all others to
  // the controller configuration.
  auto isPlantKey = [](const std::string& k) {
    return k.rfind("simulation.", 0) == 0 || k.rfind("standing.", 0) == 0 || k.rfind("robot.", 0) == 0 || k.rfind("pd.", 0) == 0;
  };
  for (const auto& o : overrides) {
    const auto eq = o.find('=');
    if (eq != std::string::npos && isPlantKey(o.substr(0, eq))) {
      cfg.set(o.substr(0, eq), o.substr(eq + 1));
      std::printf("# plant override: %s\n", o.c_str());
    }
  }
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  const model::RobotModel robot(desc + "/" + cfg.getString("robot.urdf"), cfg.getDouble("robot.armature"));
  sim::Simulator simulator(desc + "/" + cfg.getString("robot.mjcf"), HC_G1_MESH_DIR, robot.model(), robot.limits().effort,
                           simulatorOptions(cfg));
  Eigen::VectorXd q0 = robot.standingConfiguration(cfg.getDouble("standing.hip_pitch"), cfg.getDouble("standing.knee"),
                                                    cfg.getDouble("standing.shoulder_roll"));
  q0(2) += cfg.getDouble("standing.clearance");
  simulator.reset(q0, Eigen::VectorXd::Zero(robot.model().nv));
  if (!log_path.empty()) simulator.openLog(log_path, log_every);
  if (controller != "pd" && controller != "wbc") throw std::runtime_error("unknown controller " + controller + " (pd | wbc)");
  common::MotorCommand cmd;  // preallocated, persistent across ticks
  cmd.resize(robot.kNj);
  common::RobotState st;     // the controller's state (estimate or ground truth), persistent across ticks
  st.q.setZero(robot.model().nq);
  st.v.setZero(robot.model().nv);
  cmd.q_des = q0.tail(robot.kNj);
  cmd.kp.setConstant(cfg.getDouble("pd.kp"));
  cmd.kd.setConstant(cfg.getDouble("pd.kd"));
  for (const auto& k : cfg.unusedKeys()) std::fprintf(stderr, "warning: unused config key %s\n", k.c_str());
  std::unique_ptr<controllers::WbcDemoController> wbc;
  std::vector<std::unique_ptr<apps::WbcShadow>> shadows;
  common::Config wcfg;
  if (controller == "wbc") {
    wcfg = common::Config::fromFile(wbc_config);
    if (!mode_override.empty()) wcfg.set("wbc.mode", mode_override);
    if (!backend_override.empty()) wcfg.set("wbc.backend", backend_override);
    for (const auto& o : overrides) {
      const auto eq = o.find('=');
      if (eq == std::string::npos) throw std::runtime_error("--set expects section.key=value, got " + o);
      if (isPlantKey(o.substr(0, eq))) continue;
      wcfg.set(o.substr(0, eq), o.substr(eq + 1));
      std::printf("# override: %s\n", o.c_str());
    }
    wbc = std::make_unique<controllers::WbcDemoController>(robot, wcfg, controllers::demoFromString(demo));
    common::RobotState s0;
    const auto g0 = simulator.groundTruth();
    s0.q = g0.q;
    s0.v = g0.v;
    s0.source = common::RobotState::Source::GroundTruth;
    s0.valid = true;
    wbc->initialize(s0);
    wbc->own_fallback = !use_safety;  // with the supervisor, it decides the fallback (D-035)
    for (const auto& s : shadow_specs) shadows.push_back(std::make_unique<apps::WbcShadow>(robot, s, controllers::demoFromString(demo), s0, shadow_csv));
  }
  if (estimator != "none" && estimator != "kf") throw std::runtime_error("unknown estimator " + estimator + " (none | kf)");
  estimation::KinematicKf kf(robot, kfSettings(wcfg));
  safety::SafetySupervisor supervisor(robot.limits().effort, robot.limits().q_min, robot.limits().q_max, robot.limits().v_max,
                                      safetySettings(wcfg));
  EstimationErrors est_err;
  std::unique_ptr<controllers::ControlLoop<controllers::WbcDemoController>> loop;
  if (wbc)
    loop = std::make_unique<controllers::ControlLoop<controllers::WbcDemoController>>(*wbc, estimator == "kf" ? &kf : nullptr,
                                                                                    use_safety ? &supervisor : nullptr, robot.model().nq,
                                                                                    robot.model().nv, robot.kNj);
  {  // initialization from ground truth (allowed: PLAN §6.8)
    const auto g0 = simulator.groundTruth();
    const Eigen::Quaterniond q0b(g0.q(6), g0.q(3), g0.q(4), g0.q(5));
    kf.reset(g0.q.head<3>(), q0b.toRotationMatrix() * g0.v.head<3>(), simulator.observe());
  }
  std::printf("# g1_sim: config %s, controller %s%s, duration %.2f s\n# plant: %s\n", config_path.c_str(), controller.c_str(),
              controller == "wbc" ? (" (demo " + demo + ", mode " + wcfg.getString("wbc.mode") + ", backend " + wcfg.getString("wbc.backend") +
                                     ", state: " + (estimator == "kf" ? std::string("ESTIMATED (KF)") : std::string("GROUND TRUTH")) + ")").c_str() : "",
              duration, simulator.describe().c_str());
  std::FILE* csv = csv_path.empty() ? nullptr : std::fopen(csv_path.c_str(), "w");
  if (csv)
    std::fprintf(csv, "t,phase,ok,fallback,com_ref_x,com_ref_y,com_ref_z,com_x,com_y,com_z,ori_err,lambda_l_fz,lambda_r_fz,gt_l_fz,gt_r_fz,"
                      "contact_l,contact_r,swing_ref_z,swing_z,tau_ratio_max,tau_sat_joint,solve_us,total_us,dyn_res,levels,status,reason,"
                      "plant_contacts_l,plant_contacts_r,applied_tau_ratio,other_contacts,failed_level,qp_status,qp_iter,hard_infeasibility,infeasible_group,infeasible_index,"
                      "tau_rate_max,tau_rate_joint,level_dof,level_res\n");

  const double control_dt = 0.002;  // 500 Hz command rate
  const auto t0 = std::chrono::steady_clock::now();
  bool fell = false;
  std::map<std::string, int> other_pairs;  // non-foot plant contacts, contact-ticks per body pair
  std::vector<double> lat;
  RegularizationStats reg_stats;
  Eigen::VectorXd prev_tau_ff;
  double max_tau_rate = 0.0, sum_tau_rate2 = 0.0, tick_tau_rate = 0.0;
  long n_tau_rate = 0;
  int tick_tau_rate_joint = -1;
  std::vector<double> tick_rate;  // D-054: per tick, the largest joint torque rate [N m/s] (distribution)
  tick_rate.reserve(static_cast<std::size_t>(duration / control_dt) + 8);
  long solver_failures = 0, degraded_ticks = 0;
  double worst_com = 0.0, worst_tau = 0.0, worst_dyn = 0.0;
  for (double t = 0.0; t < duration - 1e-9; t += control_dt) {
    const bool pushing = push[0] >= 0 && t >= push[0] && t < push[0] + push[1];
    Eigen::Matrix<double, 6, 1> w = Eigen::Matrix<double, 6, 1>::Zero();
    if (pushing) w.head<3>() << push[2], push[3], push[4];
    simulator.setExternalWrench("pelvis", w);
    const auto gt = simulator.groundTruth();
    const common::RobotObservation& obs = simulator.observe();
    if (wbc) {
      st.q = gt.q;  // ground truth (used only without the estimator), with its own time
      st.v = gt.v;
      st.source = common::RobotState::Source::GroundTruth;
      st.valid = true;
      st.t_ns = static_cast<int64_t>(std::llround(gt.t * 1e9));
      // The operational tick (review finding 3): observation check -> estimator -> state check -> controller ->
      // supervisor (checkpoint 3 inside). The estimate keeps its own time stamp.
      const auto& out = loop->tick(t, gt.t, obs, &st, cmd, inject_fail >= 0.0 && t >= inject_fail);
      if (estimator == "kf") est_err.add(loop->state(), gt);
      for (auto& s : shadows)
        s->tick(t, loop->state(), control_dt, robot.jointNames(), shadow_gains > 0 && std::lround(t / control_dt) % shadow_gains == 0);
      const auto& ds = wbc->status();
      lat.push_back(out.total_us);
      reg_stats.add(wbc->wbc(), out);
      if (t > 0.5) worst_com = std::max(worst_com, (ds.com - ds.com_ref).norm());
      Eigen::Index tj = 0;
      const double tr = (out.tau.cwiseAbs().cwiseQuotient(robot.limits().effort)).maxCoeff(&tj);
      // Applied feed-forward torque (the WBC torque on usable ticks, a reused one otherwise; the PD
      // fallback's torque is computed by the motors and is not included).
      const double applied = ds.fallback ? 0.0 : (cmd.tau_ff.cwiseAbs().cwiseQuotient(robot.limits().effort)).maxCoeff();
      worst_tau = std::max(worst_tau, applied);
      if (t > 0.5 && prev_tau_ff.size() == cmd.tau_ff.size() && !ds.fallback) {  // tick-to-tick feed-forward torque change
        double s2 = 0.0, mx = 0.0;  // scalar loop: no temporary in the loop (D-045)
        for (Eigen::Index j = 0; j < cmd.tau_ff.size(); ++j) {
          const double d = (cmd.tau_ff(j) - prev_tau_ff(j)) / control_dt;
          max_tau_rate = std::max(max_tau_rate, std::abs(d));
          if (std::abs(d) > mx) tick_tau_rate_joint = static_cast<int>(j);
          mx = std::max(mx, std::abs(d));
          s2 += d * d;
        }
        tick_tau_rate = mx;
        tick_rate.push_back(mx);
        sum_tau_rate2 += s2 / static_cast<double>(cmd.tau_ff.size());
        ++n_tau_rate;
      }
      prev_tau_ff = cmd.tau_ff;  // same size after the first tick: no reallocation
      if (out.ok) worst_dyn = std::max(worst_dyn, out.dynamics_residual);
      if (!out.ok) ++solver_failures;
      if (out.degraded) ++degraded_ticks;
      if (csv)
        std::fprintf(csv, "%.4f,%s,%d,%d,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.2f,%.2f,%.2f,%.2f,%d,%d,%.5f,%.5f,%.4f,%s,%.1f,%.1f,%.2e,%zu,%s,%s,%d,%d,%.4f,%d,%d,%d,%d,%.3e,%s,%d,%.1f,%s,%s,%s\n", t,
                     ds.phase.c_str(), out.ok, ds.fallback, ds.com_ref.x(), ds.com_ref.y(), ds.com_ref.z(), ds.com.x(), ds.com.y(), ds.com.z(),
                     ds.orientation_error, out.wrench[0](2), out.wrench[1](2), gt.foot_wrench[0](2), gt.foot_wrench[1](2), ds.contact[0],
                     ds.contact[1], ds.swing_ref.z(), ds.swing.z(), tr, robot.jointNames()[static_cast<std::size_t>(tj)].c_str(), out.solve_us,
                     out.total_us, out.dynamics_residual, out.level_residual.size(), wbc::toString(out.status), out.reason[0] == '\0' ? "-" : out.reason,
                     gt.foot_contacts[0], gt.foot_contacts[1], applied, gt.other_contacts, out.lex.failed_level,
                     out.lex.failed_level >= 0 ? out.lex.levels.back().qp_status : 0,
                     out.lex.failed_level >= 0 ? out.lex.levels.back().qp_iterations : 0, out.lex.hard_infeasibility,
                     out.infeasible_group ? out.infeasible_group : "-", out.infeasible_index, tick_tau_rate,
                     tick_tau_rate_joint >= 0 ? robot.jointNames()[static_cast<std::size_t>(tick_tau_rate_joint)].c_str() : "-",
                     levelDof(out).c_str(), levelRes(out).c_str());
    }
    simulator.setCommand(cmd);
    simulator.advance(control_dt);
    const auto g = simulator.groundTruth();
    if (g.other_contacts > 0)  // attribute non-foot plant contacts (diagnostics only; this loop is not real time)
      for (const auto& pair : simulator.otherContactPairs()) ++other_pairs[pair];
    if (g.q(2) < 0.4) {
      fell = true;
      std::printf("FALL detected at t = %.3f s (base height %.3f m)\n", g.t, g.q(2));
      break;
    }
  }
  if (csv) std::fclose(csv);
  if (wbc) {
    std::sort(lat.begin(), lat.end());
    auto pct = [&](double p) { return lat.empty() ? 0.0 : lat[std::min(lat.size() - 1, static_cast<std::size_t>(p * static_cast<double>(lat.size())))]; };
    const auto& ds = wbc->status();
    std::printf("wbc: ticks %zu | failures %ld, fallback ticks %ld | max CoM tracking error %.4f m (t > 0.5 s) | max applied |tau|/effort %.2f | "
                "worst dynamics residual %.1e | latency median %.0f us, P95 %.0f, P99 %.0f, max %.0f\n",
                lat.size(), ds.wbc_failures, ds.fallback_ticks, worst_com, worst_tau, worst_dyn, pct(0.5), pct(0.95), pct(0.99),
                lat.empty() ? 0.0 : lat.back());
    reg_stats.print();
    std::printf("torque rate (feed-forward, t > 0.5 s): max %.0f N m/s, RMS %.0f N m/s\n", max_tau_rate,
                n_tau_rate ? std::sqrt(sum_tau_rate2 / static_cast<double>(n_tau_rate)) : 0.0);
    std::sort(tick_rate.begin(), tick_rate.end());
    auto tp = [&](double p) { return tick_rate.empty() ? 0.0 : tick_rate[std::min(tick_rate.size() - 1, static_cast<std::size_t>(p * static_cast<double>(tick_rate.size())))]; };
    std::printf("torque rate per tick (largest joint, D-054): P50 %.0f, P95 %.0f, P99 %.0f N m/s | WBC not ok %ld ticks, degraded %ld ticks\n",
                tp(0.5), tp(0.95), tp(0.99), solver_failures, degraded_ticks);
  }
  for (auto& s : shadows) s->print();
  if (!other_pairs.empty()) {
    std::printf("non-foot contacts (contact-ticks per body pair):");
    for (const auto& [pair, n] : other_pairs) std::printf(" [%s: %d]", pair.c_str(), n);
    std::printf("\n");
  }
  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  simulator.closeLog();
  const auto g = simulator.groundTruth();
  const Eigen::Quaterniond qb(g.q(6), g.q(3), g.q(4), g.q(5));
  const double tilt = std::acos(std::min(1.0, (qb.toRotationMatrix() * Eigen::Vector3d::UnitZ()).z()));
  if (estimator == "kf") est_err.print();
  if (wbc && use_safety) {
    printSafety(supervisor);
    std::printf("checkpoints: %ld ticks without a controller (invalid observation or state)", loop->skippedTicks());
    if (estimator == "kf")
      std::printf(" | KF: accepted %ld, rejected %ld (last: %s), decomposition failures %ld, gated feet %ld + %ld, max NIS %.1f, valid %d",
                  kf.status().accepted, kf.status().rejected_count, kf.status().rejected[0] ? kf.status().rejected : "-",
                  kf.status().decomposition_failures, kf.status().gated[0], kf.status().gated[1], kf.status().max_nis, kf.status().valid);
    std::printf("\n");
  }
  std::printf("t %.3f s | base (%.4f, %.4f, %.4f) m, tilt %.4f rad | foot normal forces %.1f + %.1f N (m g %.1f N) | %s\n", g.t,
              g.q(0), g.q(1), g.q(2), tilt, g.foot_wrench[0](2), g.foot_wrench[1](2), robot.mass() * 9.81, fell ? "FELL" : "standing");
  std::printf("wall %.3f s, real-time factor %.1fx (%lld physics steps)\n", wall, g.t / wall, static_cast<long long>(simulator.steps()));
  return fell ? 1 : 0;
}
