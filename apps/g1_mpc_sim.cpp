// G1 in MuJoCo with the centroidal MPC + WBC (lockstep). The controller uses GROUND-TRUTH state (M5 adds
// the estimator); the MPC solve does not advance simulated time, and its policy reaches the WBC
// mpc.policy_delay after the state it was computed from.
// Usage: g1_mpc_sim [--config simulation.conf] [--wbc-config wbc_weighted.conf] [--mpc-config mpc.conf] [--profile profile_c.conf]
//                   [--gait stand|step|walk] [--vx V] [--vy V] [--wz W] [--stop-at T] [--shadow] [--estimator none|kf]
//                   [--duration S]
//                   [--push T0 DURATION FX FY FZ] [--csv FILE] [--log FILE] [--log-every N] [--set key=value ...]
#include "humanoid_common/config.hpp"
#include "humanoid_controllers/control_loop.hpp"
#include "humanoid_controllers/mpc_wbc_controller.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mpc/plan_dynamics.hpp"
#include "humanoid_mujoco/observation_channel.hpp"
#include "humanoid_mujoco/simulator.hpp"
#include "estimation_eval.hpp"
#include "integration_study.hpp"
#include "wbc_diag.hpp"
#include "safety_app.hpp"
#include "qp_shadow.hpp"
#include "sim_config.hpp"
#include "state_error.hpp"
#include "tilt_sensitivity.hpp"
#include "actuator_use.hpp"
#include "certifier_watch.hpp"
#include "torque_attribution.hpp"

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/frames.hpp>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <pthread.h>
#include <sched.h>

using namespace hc;

namespace {
struct Stats {
  std::vector<double> v;
  void add(double x) { v.push_back(x); }
  double pct(double p) {
    if (v.empty()) return std::nan("");
    std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, static_cast<std::size_t>(p * static_cast<double>(v.size())))];
  }
  double mean() const { return v.empty() ? std::nan("") : std::accumulate(v.begin(), v.end(), 0.0) / static_cast<double>(v.size()); }
  double max() { return v.empty() ? std::nan("") : *std::max_element(v.begin(), v.end()); }
};

// Diagnostics (D-047): ground-truth substitution per channel. Bits of a channel mask:
enum Channel : unsigned { kOri = 1u, kOmega = 2u, kVel = 4u, kPos = 8u, kJoints = 16u, kTilt = 32u, kYaw = 64u };
unsigned parseChannels(const std::string& list) {
  unsigned m = 0;
  std::size_t a = 0;
  while (a <= list.size()) {
    const std::size_t b = std::min(list.find(',', a), list.size());
    const std::string c = list.substr(a, b - a);
    if (c == "ori") m |= kOri;
    else if (c == "omega") m |= kOmega;
    else if (c == "vel") m |= kVel;
    else if (c == "pos") m |= kPos;
    else if (c == "joints") m |= kJoints;
    else if (c == "tilt") m |= kTilt;  // D-056: roll and pitch from the truth, heading from the estimate
    else if (c == "yaw") m |= kYaw;    // D-056: heading from the truth, roll and pitch from the estimate
    else if (c == "all") m |= kOri | kOmega | kVel | kPos | kJoints;
    else if (c == "none" || c.empty()) {}
    else throw std::runtime_error("unknown channel " + c + " (ori, tilt, yaw, omega, vel, pos, joints, all, none)");
    a = b + 1;
  }
  return m;
}
// out = the estimate with the channels in `mask` taken from the truth (Pinocchio conventions: q base (p, quat xyzw),
// v LOCAL [lin; ang]). Linear velocity is substituted in world axes and expressed in out's own orientation; the
// estimate keeps its time stamp and validity.
void mixState(const common::RobotState& est, const Eigen::VectorXd& gq, const Eigen::VectorXd& gv, unsigned mask, common::RobotState& out) {
  out = est;
  auto rot = [](const Eigen::VectorXd& q) { return Eigen::Quaterniond(q(6), q(3), q(4), q(5)).normalized().toRotationMatrix(); };
  const Eigen::Vector3d v_world = (mask & kVel) ? Eigen::Vector3d(rot(gq) * gv.head<3>()) : Eigen::Vector3d(rot(est.q) * est.v.head<3>());
  if (mask & kOri) out.q.segment<4>(3) = gq.segment<4>(3);
  if (mask & (kTilt | kYaw)) {  // R = Rz(psi) R_tilt: swap one factor between truth and estimate (D-056)
    const Eigen::Matrix3d Rt = rot(gq), Re = rot(est.q);
    const double yt = std::atan2(Rt(1, 0), Rt(0, 0)), ye = std::atan2(Re(1, 0), Re(0, 0));
    const Eigen::Matrix3d Rz_t = Eigen::AngleAxisd(yt, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Matrix3d Rz_e = Eigen::AngleAxisd(ye, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Matrix3d R = (mask & kTilt) ? Eigen::Matrix3d(Rz_e * Rz_t.transpose() * Rt) : Eigen::Matrix3d(Rz_t * Rz_e.transpose() * Re);
    const Eigen::Quaterniond qr(R);
    out.q.segment<4>(3) << qr.x(), qr.y(), qr.z(), qr.w();  // Pinocchio (x, y, z, w)
  }
  if (mask & kPos) out.q.head<3>() = gq.head<3>();
  if (mask & kOmega) out.v.segment<3>(3) = gv.segment<3>(3);
  if (mask & kJoints) {
    out.q.tail(gq.size() - 7) = gq.tail(gq.size() - 7);
    out.v.tail(gv.size() - 6) = gv.tail(gv.size() - 6);
  }
  out.v.head<3>() = rot(out.q).transpose() * v_world;
}
Eigen::Vector3d rpy(const Eigen::Matrix3d& R) {  // ZYX: R = Rz(yaw) Ry(pitch) Rx(roll)
  return Eigen::Vector3d(std::atan2(R(2, 1), R(2, 2)), std::asin(std::clamp(-R(2, 0), -1.0, 1.0)), std::atan2(R(1, 0), R(0, 0)));
}
Eigen::Matrix3d baseRotation(const Eigen::VectorXd& q) { return Eigen::Quaterniond(q(6), q(3), q(4), q(5)).normalized().toRotationMatrix(); }
}  // namespace

int main(int argc, char** argv) {
  std::string config_path = std::string(HC_G1_CONFIG_DIR) + "/simulation.conf";
  std::string wbc_config = std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf";
  std::string mpc_config = std::string(HC_G1_CONFIG_DIR) + "/mpc.conf";
  std::string profile_config, certify_dir;
  std::string gait = "stand", csv_path, log_path, estimator = "none";
  double duration = 5.0, vx = 0.0, vy = 0.0, wz = 0.0, stop_at = -1.0;
  double push[5] = {-1, 0, 0, 0, 0};
  int log_every = 10;
  bool shadow = false, use_safety = true, print_footholds = false, realtime = false;
  int steps_prev = 0;
  double inject_nan = -1.0;   // fault injection: a NaN joint velocity in the sensor stream from this time [s]
  double inject_nan_for = 1e9;  // ... for this long [s] (default: permanently)
  double late_td[3] = {-1, -1, 0}, early_td[2] = {-1, -1}, lift[4] = {-1, -1, 0, 0};  // contact fault injection (D-043)
  double rnd_fault[2] = {0.0, 0.0}, rnd_td_delay = 0.0;  // robustness sweeps (finding 9): seeded by simulation.seed
  std::string plan_fault;       // --inject-plan-fault: non_finite | initial_state | defect | late_friction | solver
  double plan_fault_t = -1.0, plan_fault_dur = 0.0;
  double inject_fail = -1.0;  // fault injection: the controller reports failure from this time [s]
  // Diagnostics (D-047): synchronized logs, ground-truth substitution per channel and consumer, absolute base reference.
  std::string diag_csv_path, horizon_csv_path, mix_all, mix_mpc, mix_wbc, mix_contact;
  bool abs_base_ref = false;
  std::string oracle_gyro = "none", oracle_ori = "none";
  struct PacketWindow { std::string kind; double t0, dur; };
  std::vector<PacketWindow> packet_windows;  // D-050: sensor-stream faults (corrupt | drop | outage | delay | reorder | intermittent)
  double packet_delay = 0.015;
  int packet_period = 10;
  std::string mpc_timing_csv;   // D-053: one row per MPC request (phase times, request/worker/receipt stamps) + activations
  int cpu_rt = -1, cpu_mpc = -1;  // D-053: pin the control (RT) thread and the MPC worker (own threads only; unprivileged)
  double obs_window = 0.0;        // D-055: EKF local observability Gramian over windows of this length [s] (0: off)
  std::string obs_csv;            // D-055: one row per window
  double drift_pos[2] = {0.0, 0.0};  // synthetic horizontal base-position ramp [m/s] on the ground-truth state (diagnostics)  // kf | ctl | both: the true bias removed for that consumer
  // D-058: controlled state errors (apps/state_error.hpp) and per-term base-pose substitution inside the WBC.
  apps::StateErrorInjector err;
  std::string err_into = "all", err_replay, err_replay_axes, est_error_csv, wbc_terms, wbc_term_source = "truth", sens_csv, qp_shadow_csv, plan_tau_csv, integration_csv, torque_attr;
  bool mix_tilt_stance = false, err_joints = false;
  int sens_every = 5;
  std::vector<std::string> overrides;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) throw std::runtime_error("missing value after " + a);
      return argv[++i];
    };
    if (a == "--config") config_path = next();
    else if (a == "--wbc-config") wbc_config = next();
    else if (a == "--mpc-config") mpc_config = next();
    else if (a == "--certify") certify_dir = next();  // DEPLOYMENT: its command certifier watches every command, changes nothing
    else if (a == "--profile") profile_config = next();  // overlaid on the MPC configuration, below --set
    else if (a == "--gait") gait = next();
    else if (a == "--vx") vx = std::stod(next());
    else if (a == "--vy") vy = std::stod(next());
    else if (a == "--wz") wz = std::stod(next());
    else if (a == "--shadow") shadow = true;
    else if (a == "--stop-at") stop_at = std::stod(next());
    else if (a == "--estimator") estimator = next();
    else if (a == "--no-safety") use_safety = false;
    else if (a == "--inject-nan") inject_nan = std::stod(next());
    else if (a == "--inject-nan-for") inject_nan_for = std::stod(next());
    else if (a == "--inject-late-touchdown") {  // SIDE T DELAY: the next touchdown of SIDE (0 left, 1 right) after T is accepted DELAY late
      late_td[0] = std::stod(next());
      late_td[1] = std::stod(next());
      late_td[2] = std::stod(next());
    } else if (a == "--inject-early-touchdown") {  // SIDE T: the next swing of SIDE after T is declared down at phase 0.7
      early_td[0] = std::stod(next());
      early_td[1] = std::stod(next());
    } else if (a == "--lift-foot") {  // SIDE T DURATION FZ: upward force FZ [N] on the ankle_roll body (contact loss)
      lift[0] = std::stod(next());
      lift[1] = std::stod(next());
      lift[2] = std::stod(next());
      lift[3] = std::stod(next());
    } else if (a == "--random-faults") {  // P_MPC P_WBC: per MPC solve / per WBC tick probability of an injected solver failure
      rnd_fault[0] = std::stod(next());
      rnd_fault[1] = std::stod(next());
    } else if (a == "--random-touchdown-delay") {  // MAX: every touchdown is detected U[0, MAX] s late (contact uncertainty)
      rnd_td_delay = std::stod(next());
    } else if (a == "--inject-plan-fault") {  // KIND T DURATION: corrupt every MPC plan in [T, T + DURATION) (D-041)
      plan_fault = next();
      plan_fault_t = std::stod(next());
      plan_fault_dur = std::stod(next());
    }
    else if (a == "--inject-controller-failure") inject_fail = std::stod(next());
    else if (a == "--diag-csv") diag_csv_path = next();        // 500 Hz: true vs estimated base state, WBC references and feedback
    else if (a == "--horizon-csv") horizon_csv_path = next();  // per MPC solve: whole-horizon orientation, momentum, wrenches, cost, active rows
    else if (a == "--mix") mix_all = next();                   // CHANNELS (ori,omega,vel,pos,joints,all): truth for every consumer (KF)
    else if (a == "--mix-mpc") mix_mpc = next();               // ... for the MPC's measured state only
    else if (a == "--mix-wbc") mix_wbc = next();               // ... for the WBC (and the supervisor) only
    else if (a == "--mix-contact") mix_contact = next();       // ... for touchdown / contact-loss detection only
    else if (a == "--abs-base-ref") abs_base_ref = true;
    else if (a == "--oracle-gyro") oracle_gyro = next();    // kf | ctl | both | none: the simulator's true gyro bias removed (diagnostics)
    else if (a == "--oracle-ori") oracle_ori = next();
    else if (a == "--packet-fault") {  // KIND T0 DURATION: a sensor-stream fault window (D-050; repeatable)
      PacketWindow w;
      w.kind = next();
      w.t0 = std::stod(next());
      w.dur = std::stod(next());
      packet_windows.push_back(w);
    } else if (a == "--packet-period") packet_period = std::stoi(next());   // intermittent: every N-th packet corrupt
    else if (a == "--packet-delay") packet_delay = std::stod(next());       // delay: [s]
    else if (a == "--drift-pos") {  // VX VY: ground truth with base position + (VX, VY) t and velocity + (VX, VY), every consumer (no KF)
      drift_pos[0] = std::stod(next());
      drift_pos[1] = std::stod(next());
    }      // ... the true IMU orientation bias removed       // WBC pelvis orientation reference absolute (planner heading, initial tilt)
    else if (a == "--err") {  // AXIS KIND AMP PARAM (repeatable): injected into the ground-truth state
      apps::ErrorSpec e;
      e.axis = apps::errAxis(next());
      e.kind = next();
      e.amp = std::stod(next());
      e.param = std::stod(next());
      err.specs.push_back(e);
    } else if (a == "--err-into") err_into = next();          // all | comma list of wbc, mpc, contact
    else if (a == "--err-window") {  // T_ON RAMP T_OFF
      err.t_on = std::stod(next());
      err.ramp = std::stod(next());
      err.t_off = std::stod(next());
    } else if (a == "--err-pivot") {
      const std::string v = next();
      if (v != "stance" && v != "base") throw std::runtime_error("--err-pivot expects stance or base");
      err.pivot_stance = v == "stance";
    } else if (a == "--err-replay") {  // FILE AXES GAIN SHIFT: a recorded estimation error (--est-error-csv) on the true state
      err_replay = next();
      err_replay_axes = next();
      err.replay_gain = std::stod(next());
      err.replay_shift = std::stod(next());
    } else if (a == "--err-joints") err_joints = true;        // the erroneous state carries the encoders' noise and bias (as an estimator's)
    else if (a == "--est-error-csv") est_error_csv = next();  // record the estimator's error per tick (also when not used: --mix all)
    else if (a == "--mix-tilt-stance") mix_tilt_stance = true;  // the WBC's true-tilt substitution pivots about the stance soles
    else if (a == "--wbc-terms") {  // SOURCE LIST: these WBC terms see the other base pose
      wbc_term_source = next();     // truth: the pose without the tilt error; error: the pose with it
      wbc_terms = next();           // comma list of gravity, cpos, cori, com, base, momentum, wrench, swing, all
      if (wbc_term_source != "truth" && wbc_term_source != "error") throw std::runtime_error("--wbc-terms expects truth or error, then the terms");
    } else if (a == "--sens-csv") sens_csv = next();          // shadow WBC solves at perturbed tilt (D-058)
    else if (a == "--plan-torques") plan_tau_csv = next();    // D-064: joint torques implied by every plan, per stage
    else if (a == "--torque-attribution") torque_attr = next();  // D-064: PREFIX of the logs for scripts/torque_attribution.py
    else if (a == "--integration-study") integration_csv = next();  // D-065: every plan integrated with other one-step methods
    else if (a == "--qp-shadow") qp_shadow_csv = next();      // D-059: every MPC QP solved again with other initialisations
    else if (a == "--sens-every") sens_every = std::stoi(next());
    else if (a == "--print-footholds") print_footholds = true;
    else if (a == "--realtime") realtime = true;
    else if (a == "--mpc-timing-csv") mpc_timing_csv = next();
    else if (a == "--ekf-observability") obs_window = std::stod(next());
    else if (a == "--ekf-observability-csv") obs_csv = next();
    else if (a == "--cpu-rt") cpu_rt = std::stoi(next());
    else if (a == "--cpu-mpc") cpu_mpc = std::stoi(next());
    else if (a == "--duration") duration = std::stod(next());
    else if (a == "--push") for (double& p : push) p = std::stod(next());
    else if (a == "--csv") csv_path = next();
    else if (a == "--log") log_path = next();
    else if (a == "--log-every") log_every = std::stoi(next());
    else if (a == "--set") overrides.push_back(next());
    else {
      std::fprintf(stderr, "usage: g1_mpc_sim [--config F] [--wbc-config F] [--mpc-config F] [--gait stand|step|walk] [--vx V] [--vy V] "
                           "[--wz W] [--shadow] [--duration S] [--push T0 DUR FX FY FZ] [--csv F] [--log F] [--log-every N] [--set k=v]\n");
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
  const Eigen::VectorXd q_nominal = q0;
  q0(2) += cfg.getDouble("standing.clearance");
  simulator.reset(q0, Eigen::VectorXd::Zero(robot.model().nv));
  if (!log_path.empty()) simulator.openLog(log_path, log_every);

  common::Config ccfg = common::Config::fromFile(wbc_config);
  ccfg.merge(common::Config::fromFile(mpc_config));
  if (!profile_config.empty()) {
    ccfg.merge(common::Config::fromFile(profile_config));
    std::printf("# profile: %s\n", profile_config.c_str());
  }
  for (const auto& o : overrides) {
    const auto eq = o.find('=');
    if (eq == std::string::npos) throw std::runtime_error("--set expects section.key=value, got " + o);
    if (isPlantKey(o.substr(0, eq))) continue;
    ccfg.set(o.substr(0, eq), o.substr(eq + 1));
    std::printf("# override: %s\n", o.c_str());
  }
  controllers::MpcWbcController ctl(robot, ccfg, q_nominal);
  ctl.shadow = shadow;
  ctl.own_fallback = !use_safety;  // with the supervisor, it decides the fallback (D-035)
  ctl.use_policy_references = ccfg.getBool("mpc.use_policy_references", true);
  ctl.use_policy_feedforward = ccfg.getBool("mpc.use_policy_feedforward", true);
  if (cpu_rt >= 0) {  // the calling (control) thread; the simulator runs in it too
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu_rt, &set);
    if (pthread_setaffinity_np(pthread_self(), sizeof(set), &set) != 0) throw std::runtime_error("cannot pin the control thread");
  }
  ctl.setWorkerCpu(cpu_mpc);
  if (realtime) ctl.setScheduler(controllers::MpcScheduler::Realtime);
  ctl.diag_absolute_base_reference = abs_base_ref;
  if (gait == "stand") ctl.setGait(planning::GaitMode::Stand);
  else if (gait == "step") ctl.setGait(planning::GaitMode::StepInPlace);
  else if (gait == "walk") ctl.setGait(planning::GaitMode::Walk, vx, vy, wz);
  else throw std::runtime_error("unknown gait " + gait + " (stand | step | walk)");
  common::RobotState st;
  st.source = common::RobotState::Source::GroundTruth;
  st.valid = true;
  // Preallocated per-tick buffers (review finding 8: no allocation in the control loop).
  common::RobotObservation obs = simulator.observe();
  sim::ObservationChannel channel(robot.kNj);
  for (const auto& w : packet_windows) channel.schedule(sim::packetFaultFromString(w.kind), w.t0, w.dur, packet_period, packet_delay);
  common::MotorCommand cmd;
  cmd.resize(robot.kNj);

  if (estimator != "none" && estimator != "kf" && estimator != "ekf") throw std::runtime_error("unknown estimator " + estimator + " (none | kf | ekf)");
  estimation::KinematicKf kf_impl(robot, kfSettings(ccfg));
  estimation::ErrorStateEkf ekf_impl(robot, ekfSettings(ccfg));
  // The estimator in the loop (D-048): the baseline KF or the bias-aware error-state EKF; nullptr = ground truth.
  estimation::StateEstimator* est = estimator == "kf" ? static_cast<estimation::StateEstimator*>(&kf_impl)
                                  : estimator == "ekf" ? static_cast<estimation::StateEstimator*>(&ekf_impl) : nullptr;
  const bool estimated = est != nullptr;
  safety::SafetySupervisor supervisor(robot.limits().effort, robot.limits().q_min, robot.limits().q_max, robot.limits().v_max,
                                      safetySettings(ccfg));
  EstimationErrors est_err;
  // Ground-truth substitution (diagnostics, D-047): the app runs the KF itself and hands the loop the mixed states.
  const unsigned m_all = parseChannels(mix_all), m_mpc = m_all | parseChannels(mix_mpc), m_wbc = m_all | parseChannels(mix_wbc),
                 m_contact = m_all | parseChannels(mix_contact);
  for (const auto* o : {&oracle_gyro, &oracle_ori})
    if (*o != "none" && *o != "kf" && *o != "ctl" && *o != "both") throw std::runtime_error("--oracle-* expects kf, ctl, both or none");
  const bool app_kf = estimated && ((m_mpc | m_wbc | m_contact) != 0 || oracle_gyro != "none" || oracle_ori != "none" || mix_tilt_stance ||
                                    !wbc_terms.empty() || !est_error_csv.empty());
  // Oracle bias handling (diagnostics, D-047): "kf" removes the true bias from the KF's input only (the controller still
  // sees it: added back to the estimate); "ctl" removes it from the controller's state only; "both" from both.
  const bool og_kf = oracle_gyro == "kf" || oracle_gyro == "both", og_ctl_add = oracle_gyro == "kf", og_ctl_sub = oracle_gyro == "ctl";
  const bool oo_kf = oracle_ori == "kf" || oracle_ori == "both", oo_ctl_add = oracle_ori == "kf", oo_ctl_sub = oracle_ori == "ctl";
  common::RobotObservation obs_kf = simulator.observe();
  common::RobotState kf_view;
  if (app_kf && realtime) throw std::runtime_error("--mix* is a lockstep diagnostic");
  if (!horizon_csv_path.empty() && realtime) throw std::runtime_error("--horizon-csv is a lockstep diagnostic");
  common::RobotState st_mpc, st_contact;
  // ---- D-058 -------------------------------------------------------------------------------------------------
  auto inList = [](const std::string& list, const std::string& x) { return (',' + list + ',').find(',' + x + ',') != std::string::npos; };
  const unsigned wbc_term_mask = [&] {
    static const std::pair<const char*, unsigned> names[] = {{"gravity", wbc::kPoseGravity}, {"cpos", wbc::kPoseContactPos},
      {"cori", wbc::kPoseContactOri}, {"com", wbc::kPoseCom}, {"base", wbc::kPoseBase}, {"momentum", wbc::kPoseMomentum},
      {"wrench", wbc::kPoseWrench}, {"swing", wbc::kPoseSwing}, {"all", wbc::kPoseAll}};
    unsigned mask = 0;
    std::stringstream ss(wbc_terms);
    std::string x;
    while (std::getline(ss, x, ',')) {
      bool known = false;
      for (const auto& [n, b] : names)
        if (x == n) {
          mask |= b;
          known = true;
        }
      if (!known) throw std::runtime_error("unknown WBC term " + x);
    }
    return mask;
  }();
  err.seed(static_cast<unsigned>(cfg.getInt("simulation.seed", 1)) + 7919u);  // its own generator: the plant's noise is unchanged
  if (!err_replay.empty()) err.loadReplay(err_replay, err_replay_axes);
  const bool use_err = err.any() || err_joints, d58 = use_err || wbc_term_mask != 0 || !sens_csv.empty() || mix_tilt_stance;
  if (use_err && estimated) throw std::runtime_error("--err* act on the ground-truth state (no --estimator)");
  if (d58 && realtime) throw std::runtime_error("the D-058 diagnostics are lockstep only");
  common::RobotState st_err, st_alt;
  pinocchio::Data pivot_data(robot.model());
  std::FILE* eecsv = est_error_csv.empty() ? nullptr : std::fopen(est_error_csv.c_str(), "w");
  if (eecsv) std::fprintf(eecsv, "t,roll,pitch,vx,vy,vz,wx,wy,wz,yaw,px,py,pz,sole_roll_l,sole_pitch_l,sole_roll_r,sole_pitch_r,conf_l,conf_r,nis_l,nis_r\n");
  std::FILE* scsv = sens_csv.empty() ? nullptr : std::fopen(sens_csv.c_str(), "w");
  std::FILE* ptcsv = plan_tau_csv.empty() ? nullptr : std::fopen(plan_tau_csv.c_str(), "w");
  std::unique_ptr<mpc::PlanDynamics> plan_dyn;
  if (ptcsv) {
    if (realtime) throw std::runtime_error("--plan-torques is a lockstep diagnostic");
    plan_dyn = std::make_unique<mpc::PlanDynamics>(robot, ccfg.getInt("mpc.horizon"));
    std::fprintf(ptcsv, "t,published,eval_us,max_ratio,max_stage,max_joint,max_base_residual,wbc_ratio,ratios\n");
  }
  if (!torque_attr.empty() && realtime) throw std::runtime_error("--torque-attribution is a lockstep diagnostic");
  std::unique_ptr<apps::TorqueAttribution> attribution =
      torque_attr.empty() ? nullptr : std::make_unique<apps::TorqueAttribution>(robot, ccfg.getInt("mpc.horizon"), ccfg.getDouble("mpc.dt"), torque_attr);
  std::FILE* icsv = integration_csv.empty() ? nullptr : std::fopen(integration_csv.c_str(), "w");
  if (icsv && realtime) throw std::runtime_error("--integration-study is a lockstep diagnostic");
  std::unique_ptr<apps::IntegrationStudy> integ = icsv ? std::make_unique<apps::IntegrationStudy>(robot, ccfg.getInt("mpc.horizon"), ccfg.getDouble("mpc.dt"), icsv) : nullptr;
  std::FILE* qcsv = qp_shadow_csv.empty() ? nullptr : std::fopen(qp_shadow_csv.c_str(), "w");
  std::unique_ptr<apps::QpShadow> qp_shadow;
  double qp_shadow_t = -1.0, tick_time = 0.0;
  if (qcsv) {
    if (realtime) throw std::runtime_error("--qp-shadow is a lockstep diagnostic");
    ctl.mpc().solver().on_qp = [&](const ocp::OcpQp& qp, const ocp::OcpQpSolution& sol, const qp::QpSolveInfo& i, int it) {
      if (!qp_shadow) qp_shadow = std::make_unique<apps::QpShadow>(qp, qcsv, 100);
      if (tick_time != qp_shadow_t) qp_shadow->beginRequest(tick_time, ccfg.getDouble("mpc.dt"));
      qp_shadow_t = tick_time;
      if (tick_time > 1.0 + 1e-9) qp_shadow->onQp(qp, sol, i, it);  // the cold start (50 iterations) is not a warm request
    };
  }
  std::unique_ptr<apps::TiltSensitivity> sens = scsv ? std::make_unique<apps::TiltSensitivity>(robot, scsv) : nullptr;
  controllers::ControlLoop<controllers::MpcWbcController> loop(ctl, estimated && !app_kf ? est : nullptr, use_safety ? &supervisor : nullptr,
                                                              robot.model().nq, robot.model().nv, robot.kNj);
  {
    const auto g0 = simulator.groundTruth();
    st.q = g0.q;
    st.v = g0.v;
    ctl.initialize(st);
    // Initialization from ground truth (allowed: PLAN §6.8): base position and world velocity.
    const Eigen::Quaterniond q0b(g0.q(6), g0.q(3), g0.q(4), g0.q(5));
    if (estimated) est->reset(g0.q.head<3>(), q0b.toRotationMatrix() * g0.v.head<3>(), simulator.observe());
  }
  std::printf("# g1_mpc_sim: gait %s (vx %.2f vy %.2f wz %.2f)%s, duration %.1f s, WBC mode %s, MPC N %s dt %s, policy delay %s s, "
              "state: %s\n# plant: %s\n",
              gait.c_str(), vx, vy, wz, shadow ? ", SHADOW (MPC not applied)" : "", duration, ccfg.getString("wbc.mode").c_str(),
              ccfg.getString("mpc.horizon").c_str(), ccfg.getString("mpc.dt").c_str(), ccfg.getString("mpc.policy_delay").c_str(),
              estimator == "kf" ? "ESTIMATED (contact-aided KF: encoders, IMU, kinematics)"
              : estimator == "ekf" ? "ESTIMATED (bias-aware error-state EKF: encoders, IMU, kinematics; D-048)" : "GROUND TRUTH", simulator.describe().c_str());
  std::FILE* csv = csv_path.empty() ? nullptr : std::fopen(csv_path.c_str(), "w");
  // Per-stage defect profile of a plan as "d0;d1;...;dN-1" (CSV diagnostics; empty on ticks without an MPC solve).
  const int horizon = ccfg.getInt("mpc.horizon");
  auto profile = [horizon](bool ticked, const std::array<float, mpc::PlanGate::kMaxStages>& a) {
    std::string out;
    if (!ticked) return out;
    char b[24];
    for (int k = 0; k < std::min(horizon, mpc::PlanGate::kMaxStages); ++k) {
      std::snprintf(b, sizeof b, k ? ";%.2e" : "%.2e", static_cast<double>(a[static_cast<std::size_t>(k)]));
      out += b;
    }
    return out;
  };
  if (csv)
    std::fprintf(csv, "t,phase,ok,fallback,policy_ok,policy_age,stance_pl_l,stance_pl_r,contact_l,contact_r,com_ref_x,com_ref_y,com_ref_z,"
                      "com_x,com_y,com_z,ori_err,mpc_fz_l,mpc_fz_r,wbc_fz_l,wbc_fz_r,gt_fz_l,gt_fz_r,swing_ref_l_z,swing_ref_r_z,sole_l_z,"
                      "sole_r_z,mpc_ticked,mpc_published,mpc_reason,mpc_us,wbc_us,tau_ratio,other_contacts,steps,cop_margin_mm,friction_use,mpc_copx_l,mpc_copy_l,mpc_copx_r,mpc_copy_r,"
                      "gate_us,init_err,def_hlin,def_hang,def_pos,def_ori,def_joint,def_stage,stance_res_plan,stance_res0_lin,stance_res0_ang,cone_viol,"
                      "st_hang,st_pos,st_ori,stage_profile_hang,stage_profile_pos,stage_profile_ori\n");

  // Diagnostic logs (D-047). Frames: roll/pitch/yaw ZYX of the pelvis in the world; omega LOCAL (pelvis axes);
  // velocities, positions, momenta and wrenches in world axes. "est" = the state the WBC used this tick.
  std::FILE* diag = diag_csv_path.empty() ? nullptr : std::fopen(diag_csv_path.c_str(), "w");
  std::FILE* hcsv = horizon_csv_path.empty() ? nullptr : std::fopen(horizon_csv_path.c_str(), "w");
  pinocchio::Data diag_data(robot.model());
  pinocchio::Data sole_data(robot.model());  // D-056: true stance-sole motion (the estimators' foot-at-rest assumption)
  Stats sole_speed, sole_rate;
  std::array<double, 2> stance_since{{-1.0, -1.0}};
  if (diag)
    std::fprintf(diag, "t,true_roll,true_pitch,true_yaw,est_roll,est_pitch,est_yaw,true_wx,true_wy,true_wz,est_wx,est_wy,est_wz,"
                       "true_vx,true_vy,true_vz,est_vx,est_vy,est_vz,true_px,true_py,true_pz,est_px,est_py,est_pz,"
                       "true_Lx,true_Ly,true_Lz,est_Lx,est_Ly,est_Lz,mpc0_Lx,mpc0_Ly,mpc0_Lz,ref_roll,ref_pitch,ref_yaw,"
                       "ref_wx,ref_wy,ref_wz,err_x,err_y,err_z,am_href_x,am_href_y,am_href_z,am_hdref_x,am_hdref_y,am_hdref_z,"
                       "conf_l,conf_r,contact_l,contact_r,pol_stance_l,pol_stance_r,pol_fz_l,pol_fz_r,pol_tx_l,pol_ty_l,pol_tx_r,pol_ty_r,"
                       "wbc_fz_l,wbc_fz_r,gt_fz_l,gt_fz_r,true_cx,true_cy,true_cz,est_cx,est_cy,est_cz,policy_ok,stale,recovering,"
                       "safety_mode,nis_l,nis_r,steps,sole_lx,sole_ly,sole_lz,sole_rx,sole_ry,sole_rz,anchor_lx,anchor_ly,anchor_lz,anchor_rx,anchor_ry,"
                       "anchor_rz,foothold_lx,foothold_ly,foothold_lz,foothold_rx,foothold_ry,foothold_rz,true_sole_lx,true_sole_ly,true_sole_rx,true_sole_ry,"
                       // D-058, per foot in sole axes [m]: centre of pressure commanded by the WBC, planned by the policy, of the plant;
                       // DCM errors in heading axes [m]: true and estimated divergent component of motion minus the planner's.
                       "wbc_copx_l,wbc_copy_l,wbc_copx_r,wbc_copy_r,pol_copx_l,pol_copy_l,pol_copx_r,pol_copy_r,gt_copx_l,gt_copy_l,gt_copx_r,gt_copy_r,"
                       "true_xi_ex,true_xi_ey,est_xi_ex,est_xi_ey,cref_x,cref_y,dcref_x,dcref_y,tau_ratio,wbc_failed,tau_rate,policy_activated,ddcref_x,ddcref_y,ddcref_z\n");
  if (hcsv)
    std::fprintf(hcsv, "t,published,reason,x0_pitch,x0_Ly,pitch,roll,Ly,Lx,fz_l,fz_r,ty_l,ty_r,cost_hlin,cost_hang,cost_pos,cost_ori,"
                       "cost_joint,cost_force,cost_torque,cost_jvel,cost_swing,active_cone,active_qpos,active_qvel,active_fzcap,"
                       "active_cone_stage0\n");

  const double dt = 0.002;
  std::mt19937_64 fault_rng(static_cast<std::uint64_t>(cfg.getDouble("simulation.seed")) * 7919u + 3u);
  std::uniform_real_distribution<double> fault_u(0.0, 1.0);
  const double mg = robot.mass() * 9.81;
  bool fell = false;
  Stats mpc_us, wbc_us, mpc_cold, gate_us, qp_its, tau_rate;
  long qp_cold_retries = 0;
  long adaptive_gate = 0, adaptive_transition = 0, adaptive_refused = 0, adaptive_extra = 0, rej_run = 0, rej_longest = 0, rej_bursts = 0;
  long adaptive_restored = 0;
  std::array<double, 7> worst_gate{};  // initial state, defects (hlin, hang, pos, ori, joint), plan stance rows
  RegularizationStats reg_stats;
  std::map<std::string, int> reject;
  std::map<std::string, int> other_pairs;
  double max_tilt = 0.0, final_tilt = 0.0;
  // Joint limits on the ground truth (D-051 measurements): deepest violation beyond the URDF limit, its joint and time,
  // ticks beyond the limit and beyond limit + the supervisor's margin, largest velocity toward a violated limit.
  double jl_max = 0.0, jl_t = -1.0, jl_vel = 0.0;
  int jl_joint = -1;
  long jl_ticks = 0, jl_ticks_margin = 0;
  std::map<std::string, int> wbc_reasons;
  Eigen::VectorXd lim_tau = Eigen::VectorXd::Zero(robot.kNj);
  double lim_max = 0.0, lim_impulse = 0.0, motor_in_impulse = 0.0, ep_start = -1.0, ep_longest = 0.0, cmd_at_deepest = 0.0;
  long episodes = 0;
  double worst_com = 0.0, worst_ori = 0.0, worst_tau = 0.0, worst_fz_sum = 0.0, worst_split = 0.0, worst_stance_res = 0.0, max_tau_rate = 0.0;
  Eigen::VectorXd prev_tau_ff = Eigen::VectorXd::Zero(robot.kNj);
  long non_foot = 0;
  const auto wall0 = std::chrono::steady_clock::now();
  const long n_ticks = std::lround(duration / dt);
  // D-053 request timing rows, preallocated (no allocation or I/O in the loop; written after the run).
  struct TimingRow {
    double t;
    bool stepping;
    controllers::MpcWbcStatus::RequestTiming rt;
    mpc::MpcTickInfo info;
    mpc::PolicyArrival arrival;
  };
  struct ActivationRow {
    double t;
    std::uint64_t seq;
    std::int64_t request_ns, activated_ns;
  };
  // D-055: local observability Gramian of the EKF's error state over a window starting at t0, referenced to the error at t0:
  //   W = sum_k Psi_k^T H_k^T R_k^-1 H_k Psi_k,  Psi_k = Reset_k Phi_k Psi_{k-1},  Psi_{t0} = I
  // (deterministic: process noise ignored). Scaled by the prior standard deviations S (W~ = S W S), an eigenvalue >= 1 means the
  // window's measurements carry more information on that direction than the prior.
  using EkfMat = estimation::ErrorStateEkf::Matrix;
  EkfMat obs_psi = EkfMat::Identity(), obs_W = EkfMat::Zero();
  double obs_t0 = -1.0;
  bool obs_walk = false;
  long obs_accepted = 0;
  Eigen::Matrix<double, 21, 1> obs_scale;
  obs_scale << 0.02, 0.02, 0.01, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.01, 0.01, 0.01, 0.1, 0.1, 0.1;
  struct ObsRow {
    double t0, t1;
    bool walk;
    Eigen::Matrix<double, 21, 1> eig;
    Eigen::Matrix<double, 21, 21> vec;
  };
  std::vector<ObsRow> obs_rows;
  if (obs_window > 0.0) obs_rows.reserve(static_cast<std::size_t>(duration / obs_window) + 4);
  std::vector<TimingRow> timing_rows;
  std::vector<ActivationRow> activation_rows;
  if (!mpc_timing_csv.empty()) {
    timing_rows.reserve(static_cast<std::size_t>(n_ticks / 5 + 16));
    activation_rows.reserve(static_cast<std::size_t>(n_ticks / 5 + 16));
  }
  // Realtime pacing (--realtime): each tick starts at an absolute monotonic deadline (clock_nanosleep,
  // unprivileged; no scheduler or CPU changes). Simulated time advances with wall time.
  Stats tick_us, wake_late_us, arrival_ms, ctl_us;  // ctl_us: the control tick alone (observation checks, estimator,
                                                    // controller, supervisor; no plant), realtime only (D-053)
  if (realtime)  // preallocated: no allocation from the measurement itself in the paced loop
    for (Stats* st_ : {&ctl_us, &tick_us, &wake_late_us, &arrival_ms}) st_->v.reserve(static_cast<std::size_t>(std::lround(duration / dt)) + 8);
  long overruns = 0;
  timespec t_start{};
  clock_gettime(CLOCK_MONOTONIC, &t_start);
  auto addNs = [](timespec a, long ns) {
    a.tv_nsec += ns;
    while (a.tv_nsec >= 1000000000L) {
      a.tv_nsec -= 1000000000L;
      ++a.tv_sec;
    }
    return a;
  };
  auto diffUs = [](const timespec& a, const timespec& b) { return 1e6 * static_cast<double>(a.tv_sec - b.tv_sec) + 1e-3 * static_cast<double>(a.tv_nsec - b.tv_nsec); };
  std::unique_ptr<apps::CertifierWatch> watcher = certify_dir.empty() ? nullptr : std::make_unique<apps::CertifierWatch>(certify_dir, robot);
  std::unique_ptr<apps::ActuatorUse> motors = certify_dir.empty() ? nullptr : std::make_unique<apps::ActuatorUse>(robot);  // D-072
  for (long tick = 0; tick < n_ticks; ++tick) {
    const double t = static_cast<double>(tick) * dt;  // integer tick time (no accumulated round-off)
    tick_time = t;
    timespec deadline{}, woke{};
    if (realtime) {
      deadline = addNs(t_start, tick * 2000000L);
      clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, nullptr);
      clock_gettime(CLOCK_MONOTONIC, &woke);
      wake_late_us.add(diffUs(woke, deadline));
    }
    if (stop_at >= 0.0 && tick == std::lround(stop_at / dt)) ctl.setGait(planning::GaitMode::Stand);  // finish the step, then stand
    if (!plan_fault.empty() && tick == std::lround(plan_fault_t / dt)) {
      const std::map<std::string, mpc::PlanFault> kinds{{"non_finite", mpc::PlanFault::NonFinite},
                                                         {"initial_state", mpc::PlanFault::InitialState},
                                                         {"defect", mpc::PlanFault::Defect},
                                                         {"late_friction", mpc::PlanFault::LateFriction},
                                                         {"solver", mpc::PlanFault::SolverFailure}};
      if (!kinds.count(plan_fault)) throw std::runtime_error("unknown --inject-plan-fault kind " + plan_fault);
      ctl.injectPlanFault(kinds.at(plan_fault), static_cast<int>(std::lround(plan_fault_dur / ccfg.getDouble("mpc.dt"))));
    }
    Eigen::Matrix<double, 6, 1> w = Eigen::Matrix<double, 6, 1>::Zero();
    if (push[0] >= 0 && t >= push[0] && t < push[0] + push[1]) w.head<3>() << push[2], push[3], push[4];
    simulator.setExternalWrench("pelvis", w);
    if (lift[0] >= 0) {
      Eigen::Matrix<double, 6, 1> wl = Eigen::Matrix<double, 6, 1>::Zero();
      if (t >= lift[1] && t < lift[1] + lift[2]) wl(2) = lift[3];
      simulator.setExternalWrench(lift[0] == 0 ? "left_ankle_roll_link" : "right_ankle_roll_link", wl);
    }
    if (late_td[0] >= 0 && tick == std::lround(late_td[1] / dt)) ctl.injectTouchdownDelay(static_cast<int>(late_td[0]), late_td[2]);
    if (rnd_fault[0] > 0.0 && tick % 10 == 0 && fault_u(fault_rng) < rnd_fault[0]) ctl.injectPlanFault(mpc::PlanFault::SolverFailure, 1);
    if (rnd_fault[1] > 0.0 && fault_u(fault_rng) < rnd_fault[1]) ctl.wbc().injectSolverFailures(1);
    if (rnd_td_delay > 0.0 && tick % 50 == 0)  // re-armed: each foot's next touchdown is detected late by a random delay
      for (int side = 0; side < 2; ++side) ctl.injectTouchdownDelay(side, rnd_td_delay * fault_u(fault_rng));
    if (early_td[0] >= 0 && tick == std::lround(early_td[1] / dt)) ctl.injectEarlyTouchdown(static_cast<int>(early_td[0]));
    const auto gt = simulator.groundTruth();
    obs = channel.deliver(t, simulator.observe());
    if (inject_nan >= 0.0 && t >= inject_nan && t < inject_nan + inject_nan_for) obs.joints.dq(3) = std::numeric_limits<double>::quiet_NaN();
    st.q = gt.q;  // ground truth (used only without the estimator), with its own time
    st.v = gt.v;
    st.t_ns = static_cast<int64_t>(std::llround(gt.t * 1e9));
    if (estimator == "none" && (drift_pos[0] != 0.0 || drift_pos[1] != 0.0)) {  // a drifting position estimate (D-047)
      st.q(0) += drift_pos[0] * gt.t;
      st.q(1) += drift_pos[1] * gt.t;
      // ... with the consistent velocity error (world (VX, VY, 0), stored LOCAL), as an estimator's velocity bias would give
      st.v.head<3>() += baseRotation(gt.q).transpose() * Eigen::Vector3d(drift_pos[0], drift_pos[1], 0.0);
    }
    if (app_kf) {  // diagnostics: the loop's own order (observation check, then the KF), then the substitution
      obs_kf = obs;
      const Eigen::Vector3d& bg = simulator.biasGyro();
      const Eigen::Vector3d& bo = simulator.biasOrientation();
      const Eigen::Quaterniond Qb(Eigen::AngleAxisd(bo.norm(), bo.norm() > 0 ? Eigen::Vector3d(bo.normalized()) : Eigen::Vector3d::UnitX()));
      auto rotateImu = [](Eigen::Vector4d& wxyz, const Eigen::Quaterniond& r) {
        const Eigen::Quaterniond q = Eigen::Quaterniond(wxyz(0), wxyz(1), wxyz(2), wxyz(3)) * r;
        wxyz << q.w(), q.x(), q.y(), q.z();
      };
      if (og_kf) obs_kf.imu.gyro -= bg;
      if (oo_kf) rotateImu(obs_kf.imu.quat_wxyz, Qb.inverse());
      if (!use_safety || supervisor.checkObservation(gt.t, obs_kf) == 0) est->update(obs_kf, ctl.contactConfidence());
      kf_view = est->state();  // the G1 pelvis IMU frame is the base frame (no mounting rotation)
      if (og_ctl_add) kf_view.v.segment<3>(3) += bg;
      if (og_ctl_sub) kf_view.v.segment<3>(3) -= bg;
      if (oo_ctl_add || oo_ctl_sub) {
        Eigen::Quaterniond qb(kf_view.q(6), kf_view.q(3), kf_view.q(4), kf_view.q(5));
        qb = qb * (oo_ctl_add ? Qb : Qb.inverse());
        kf_view.q.segment<4>(3) << qb.x(), qb.y(), qb.z(), qb.w();
      }
      mixState(kf_view, gt.q, gt.v, m_wbc, st);
      mixState(kf_view, gt.q, gt.v, m_mpc, st_mpc);
      mixState(kf_view, gt.q, gt.v, m_contact, st_contact);
      ctl.diag_mpc_state = &st_mpc;
      ctl.diag_contact_state = &st_contact;
      const auto conf = ctl.contactConfidence();
      if (mix_tilt_stance || wbc_term_mask != 0) apps::withTrueTilt(robot, pivot_data, kf_view, gt.q, conf, st_alt);
      if (mix_tilt_stance || (wbc_term_mask != 0 && wbc_term_source == "error")) st = st_alt;  // the WBC on the true tilt ...
      if (wbc_term_mask != 0) {  // ... and the chosen terms at the other pose
        if (wbc_term_source == "error") st_alt = kf_view;
        ctl.wbc().diag_q = &st_alt.q;
        ctl.wbc().diag_terms = wbc_term_mask;
      }
      if (eecsv) {
        const Eigen::Matrix3d Rt = apps::quatRot(gt.q);
        const double yaw = std::atan2(Rt(1, 0), Rt(0, 0));
        const Eigen::Vector3d th = Eigen::AngleAxisd(-yaw, Eigen::Vector3d::UnitZ()) *
                                   Eigen::Vector3d(pinocchio::log3(Eigen::Matrix3d(apps::quatRot(kf_view.q) * Rt.transpose())));
        const Eigen::VectorXd dv = kf_view.v.head<6>() - gt.v.head<6>();
        const Eigen::Vector3d dp = kf_view.q.head<3>() - gt.q.head<3>();
        std::fprintf(eecsv, "%.3f,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g", t, th(0), th(1), dv(0), dv(1), dv(2), dv(3), dv(4),
                     dv(5), th(2), dp(0), dp(1), dp(2));
        pinocchio::framesForwardKinematics(robot.model(), pivot_data, gt.q);  // true sole tilt: the world z axis seen from the sole
        for (int i = 0; i < 2; ++i) {
          const Eigen::Matrix3d Rs = pivot_data.oMf[robot.soleFrame(static_cast<model::Side>(i))].rotation();
          const double ys = std::atan2(Rs(1, 0), Rs(0, 0));
          const Eigen::Vector3d n = Eigen::AngleAxisd(-ys, Eigen::Vector3d::UnitZ()) * Eigen::Vector3d(Rs.col(2));
          std::fprintf(eecsv, ",%.6g,%.6g", -n(1), n(0));  // small angles: n = (pitch, -roll, 1)
        }
        std::fprintf(eecsv, ",%.3f,%.3f,%.3g,%.3g\n", conf[0], conf[1], est->status().nis[0], est->status().nis[1]);
      }
    }
    if (!estimated && (use_err || wbc_term_mask != 0)) {  // D-058: controlled errors on the true state, per consumer
      err.tick(t, ctl.status().contact, gt.q, gt.v);
      const auto conf = ctl.contactConfidence();
      common::RobotState truth = st;
      err.apply(truth, apps::stancePivot(robot, pivot_data, gt.q, conf), st_err);
      if (err_joints) {
        st_err.q.tail(robot.kNj) = obs.joints.q;
        st_err.v.tail(robot.kNj) = obs.joints.dq;
      }
      const bool all = err_into == "all";
      st_mpc = all || inList(err_into, "mpc") ? st_err : truth;
      st_contact = all || inList(err_into, "contact") ? st_err : truth;
      if (all || inList(err_into, "wbc")) st = st_err;
      if (wbc_term_mask != 0) {
        st_alt = wbc_term_source == "error" ? st_err : truth;
        st = wbc_term_source == "error" ? truth : st_err;
        ctl.wbc().diag_q = &st_alt.q;
        ctl.wbc().diag_terms = wbc_term_mask;
      }
      ctl.diag_mpc_state = &st_mpc;
      ctl.diag_contact_state = &st_contact;
    }
    // The operational tick (review finding 3): observation check -> estimator -> state check -> controller ->
    // supervisor. The estimate keeps its own time stamp (never the simulator's clock).
    const auto t_ctl = std::chrono::steady_clock::now();
    const auto& out = loop.tick(t, gt.t, obs, &st, cmd, inject_fail >= 0.0 && t >= inject_fail);
    if (realtime) ctl_us.add(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t_ctl).count());
    if (watcher) watcher->watch(t, obs, cmd);
    if (motors && !fell) motors->add(obs);
    if (sens && out.ok && t >= 2.0 && tick % sens_every == 0) sens->sample(t, ctl.wbc(), st.q, st.v, ctl.contactConfidence(), {1e-3, 5e-3, 1.5e-2});
    if (estimated) est_err.add(app_kf ? est->state() : loop.state(), gt);
    if (obs_window > 0.0 && estimator == "ekf" && t >= 1.0) {  // D-055 (after the MPC start; diagnostics, lockstep)
      const long acc = ekf_impl.status().accepted;
      if (acc != obs_accepted) {  // an accepted update this tick: its linearization is current
        obs_accepted = acc;
        const auto& L = ekf_impl.linearization();
        if (obs_t0 < 0.0) {
          obs_t0 = t;
          obs_psi.setIdentity();
          obs_W.setZero();
          obs_walk = false;
        }
        obs_psi = (L.Reset * L.Phi * obs_psi).eval();
        for (int i = 0; i < L.rows; ++i) {
          const Eigen::Matrix<double, 1, 21> hp = L.H.row(i) * obs_psi;
          obs_W.noalias() += hp.transpose() * hp / L.noise(i);
        }
        obs_walk = obs_walk || !(ctl.status().contact[0] && ctl.status().contact[1]);
        if (t - obs_t0 >= obs_window - 1e-9) {
          const EkfMat Ws = obs_scale.asDiagonal() * obs_W * obs_scale.asDiagonal();
          const Eigen::SelfAdjointEigenSolver<EkfMat> es(Ws);
          if (obs_rows.size() < obs_rows.capacity()) obs_rows.push_back({obs_t0, t, obs_walk, es.eigenvalues(), es.eigenvectors()});
          obs_t0 = -1.0;
        }
      }
    }
    const auto& s = ctl.status();
    if (diag) {
      const common::RobotState& used = loop.state();
      const Eigen::Matrix3d Rt = baseRotation(gt.q), Re = baseRotation(used.q);
      const Eigen::Vector3d at = rpy(Rt), ae = rpy(Re), ar = rpy(s.base_R_ref);
      const Eigen::Vector3d vt = Rt * gt.v.head<3>(), ve = Re * used.v.head<3>();
      const Eigen::Vector3d ct = pinocchio::centerOfMass(robot.model(), diag_data, gt.q);
      pinocchio::computeCentroidalMomentum(robot.model(), diag_data, gt.q, gt.v);
      const Eigen::Vector3d Lt = diag_data.hg.angular();
      const Eigen::Vector3d ce = pinocchio::centerOfMass(robot.model(), diag_data, used.q);
      pinocchio::computeCentroidalMomentum(robot.model(), diag_data, used.q, used.v);
      const Eigen::Vector3d Le = diag_data.hg.angular();
      const Eigen::Vector3d Lm = realtime ? Eigen::Vector3d::Constant(std::nan("")) : Eigen::Vector3d(robot.mass() * ctl.mpc().lastMeasuredState().segment<3>(3));
      const auto& w0 = s.sample.wrench[0];
      const auto& w1 = s.sample.wrench[1];
      std::fprintf(diag, "%.3f", t);
      auto p3 = [&](const Eigen::Vector3d& v) { std::fprintf(diag, ",%.6g,%.6g,%.6g", v(0), v(1), v(2)); };
      p3(at); p3(ae); p3(gt.v.segment<3>(3)); p3(used.v.segment<3>(3)); p3(vt); p3(ve); p3(gt.q.head<3>()); p3(used.q.head<3>());
      p3(Lt); p3(Le); p3(Lm); p3(ar); p3(s.base_w_ref); p3(s.base_error); p3(s.am_h_ref); p3(s.am_hdot_ref);
      std::fprintf(diag, ",%.3f,%.3f,%d,%d,%d,%d,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f", ctl.contactConfidence()[0],
                   ctl.contactConfidence()[1], s.contact[0], s.contact[1], s.sample.stance[0], s.sample.stance[1], w0(2), w1(2), w0(3), w0(4),
                   w1(3), w1(4), out.ok ? out.wrench[0](2) : 0.0, out.ok ? out.wrench[1](2) : 0.0, gt.foot_wrench[0](2), gt.foot_wrench[1](2));
      p3(ct); p3(ce);
      std::fprintf(diag, ",%d,%d,%d,%d,%.3g,%.3g,%d", s.policy_ok, s.stale, s.recovering, static_cast<int>(supervisor.status().mode),
                   estimated ? est->status().nis[0] : 0.0, estimated ? est->status().nis[1] : 0.0, s.steps);
      // Estimated soles (the state the WBC used; last touchdown detection), WBC contact anchors, planner footholds, true soles.
      p3(s.sole[0]); p3(s.sole[1]);
      p3(ctl.wbc().contactAnchor(0).translation()); p3(ctl.wbc().contactAnchor(1).translation());
      p3(ctl.planner().foothold(0).translation()); p3(ctl.planner().foothold(1).translation());
      pinocchio::framesForwardKinematics(robot.model(), diag_data, gt.q);
      for (int i = 0; i < 2; ++i) {
        const Eigen::Vector3d ts = diag_data.oMf[robot.soleFrame(static_cast<model::Side>(i))].translation();
        std::fprintf(diag, ",%.6g,%.6g", ts(0), ts(1));
      }
      {
        auto cop = [](const Eigen::Vector3d& f, const Eigen::Vector3d& m, const Eigen::Matrix3d& R) {  // world axes at the sole point -> sole axes
          const Eigen::Vector3d fl = R.transpose() * f, ml = R.transpose() * m;
          return fl(2) > 5.0 ? Eigen::Vector2d(-ml(1) / fl(2), ml(0) / fl(2)) : Eigen::Vector2d(std::nan(""), std::nan(""));
        };
        Eigen::Matrix3d Rsole[2];
        for (int i = 0; i < 2; ++i) Rsole[i] = diag_data.oMf[robot.soleFrame(static_cast<model::Side>(i))].rotation();
        pinocchio::Data& ed = pivot_data;
        pinocchio::framesForwardKinematics(robot.model(), ed, used.q);
        for (int i = 0; i < 2; ++i) {
          const Eigen::Matrix3d Rsu = ed.oMf[robot.soleFrame(static_cast<model::Side>(i))].rotation();
          const Eigen::Vector2d p = out.ok ? cop(out.wrench[static_cast<std::size_t>(i)].head<3>(), out.wrench[static_cast<std::size_t>(i)].tail<3>(), Rsu)
                                           : Eigen::Vector2d(std::nan(""), std::nan(""));
          std::fprintf(diag, ",%.5g,%.5g", p(0), p(1));
        }
        for (int i = 0; i < 2; ++i) {
          const auto& wp = s.sample.wrench[static_cast<std::size_t>(i)];
          const Eigen::Vector2d p = cop(wp.head<3>(), wp.tail<3>(), Rsole[i]);
          std::fprintf(diag, ",%.5g,%.5g", p(0), p(1));
        }
        for (int i = 0; i < 2; ++i) {
          const auto& wg = gt.foot_wrench[static_cast<std::size_t>(i)];
          const Eigen::Vector2d p = cop(wg.head<3>(), wg.tail<3>(), Rsole[i]);
          std::fprintf(diag, ",%.5g,%.5g", p(0), p(1));
        }
        const planning::PlanSample ps = ctl.planner().sample(t);
        pinocchio::centerOfMass(robot.model(), ed, gt.q, gt.v);
        const Eigen::Vector3d cvt = ed.vcom[0];
        pinocchio::centerOfMass(robot.model(), ed, used.q, used.v);
        const Eigen::Vector3d cve = ed.vcom[0];
        const double om = std::sqrt(9.81 / std::max(0.3, ct(2)));
        const Eigen::Vector3d xr = ps.com + ps.com_vel / om;
        const Eigen::Matrix3d Rh = Eigen::AngleAxisd(-ps.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        const Eigen::Vector3d et = Rh * (ct + cvt / om - xr), ee = Rh * (ce + cve / om - xr);
        std::fprintf(diag, ",%.5g,%.5g,%.5g,%.5g,%.6g,%.6g,%.5g,%.5g,%.3f,%d,%.1f,%d,%.5g,%.5g,%.5g\n", et(0), et(1), ee(0), ee(1), ctl.wbc().taskAs<wbc::ComTask>("com").c_ref(0),
                     ctl.wbc().taskAs<wbc::ComTask>("com").c_ref(1), ctl.wbc().taskAs<wbc::ComTask>("com").dc_ref(0),
                     ctl.wbc().taskAs<wbc::ComTask>("com").dc_ref(1),
                     out.ok ? (cmd.tau_ff.cwiseAbs().cwiseQuotient(robot.limits().effort)).maxCoeff() : 0.0, !out.ok,
                     tick > 0 ? (cmd.tau_ff - prev_tau_ff).cwiseAbs().maxCoeff() / dt : 0.0, s.policy_activated,
                     ctl.wbc().taskAs<wbc::ComTask>("com").ddc_ref(0), ctl.wbc().taskAs<wbc::ComTask>("com").ddc_ref(1),
                     ctl.wbc().taskAs<wbc::ComTask>("com").ddc_ref(2));
      }
    }
    if (hcsv && s.mpc_ticked) {
      const auto& xs = ctl.mpc().plannedStates();
      const auto& us = ctl.mpc().plannedInputs();
      const auto& ocp = ctl.mpc().ocp();
      const int N = static_cast<int>(us.size());
      auto qpitch = [](const Eigen::VectorXd& x) { return rpy(baseRotation(x.tail(30)))(1); };
      auto qroll = [](const Eigen::VectorXd& x) { return rpy(baseRotation(x.tail(30)))(0); };
      std::array<double, 9> cost{};
      int act[4] = {0, 0, 0, 0}, cone0 = 0;
      std::string prof[8];
      char b[32];
      for (int k = 0; k <= N; ++k) {
        const auto& x = xs[static_cast<std::size_t>(k)];
        const auto d = ocp.stageDiagnostics(k, x, us[static_cast<std::size_t>(std::min(k, N - 1))]);
        for (std::size_t g = 0; g < 9; ++g) cost[g] += d.cost[g];
        act[0] += d.cone_active; act[1] += d.joint_position_active; act[2] += d.joint_velocity_active; act[3] += d.normal_force_cap_active;
        if (k == 0) cone0 = d.cone_active;
        const double vals[4] = {qpitch(x), qroll(x), robot.mass() * x(4), robot.mass() * x(3)};
        for (int j = 0; j < 4; ++j) {
          std::snprintf(b, sizeof b, k ? ";%.4g" : "%.4g", vals[j]);
          prof[j] += b;
        }
        if (k < N) {
          const auto& u = us[static_cast<std::size_t>(k)];
          const double uv[4] = {u(2), u(8), u(4), u(10)};
          for (int j = 0; j < 4; ++j) {
            std::snprintf(b, sizeof b, k ? ";%.4g" : "%.4g", uv[j]);
            prof[4 + j] += b;
          }
        }
      }
      std::fprintf(hcsv, "%.3f,%d,%s,%.5g,%.5g", t, s.mpc_info.published, s.mpc_info.published ? "-" : s.mpc_info.reason, qpitch(xs[0]),
                   robot.mass() * xs[0](4));
      for (int j = 0; j < 8; ++j) std::fprintf(hcsv, ",%s", prof[j].c_str());
      for (double c : cost) std::fprintf(hcsv, ",%.5g", c);
      std::fprintf(hcsv, ",%d,%d,%d,%d,%d\n", act[0], act[1], act[2], act[3], cone0);
    }
    wbc_us.add(out.total_us);
    if (attribution && t >= 2.0) {
      if (s.mpc_ticked && s.mpc_info.published) attribution->plan(t, ctl.mpc());
      attribution->tick(t, ctl, st.q, st.v, out);
    }
    if (integ && s.mpc_ticked && s.mpc_info.published && s.mpc_ticks % 5 == 0) integ->plan(t, ctl.mpc().plannedStates(), ctl.mpc().plannedInputs(), ctl.mpc().ocp());
    if (ptcsv && s.mpc_ticked) {
      const auto tp0 = std::chrono::steady_clock::now();
      const mpc::PlanTorques& pt = plan_dyn->evaluate(ctl.mpc().plannedStates(), ctl.mpc().plannedInputs(), ccfg.getDouble("mpc.dt"));
      const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - tp0).count();
      std::fprintf(ptcsv, "%.3f,%d,%.1f,%.4f,%d,%s,%.4f,%.4f,", t, s.mpc_info.published, us, pt.max_ratio, pt.max_stage,
                   pt.max_joint >= 0 ? robot.jointNames()[static_cast<std::size_t>(pt.max_joint)].c_str() : "-", pt.max_base_residual,
                   out.ok ? (out.tau.cwiseAbs().cwiseQuotient(robot.limits().effort)).maxCoeff() : std::nan(""));
      for (int k = 0; k < pt.stages; ++k) std::fprintf(ptcsv, k ? ";%.3f" : "%.3f", pt.ratio[static_cast<std::size_t>(k)]);
      std::fprintf(ptcsv, "\n");
    }
    reg_stats.add(ctl.wbc(), out);
    if (!mpc_timing_csv.empty()) {
      if (s.mpc_ticked && timing_rows.size() < timing_rows.capacity())
        timing_rows.push_back({t, ctl.planner().mode() != planning::GaitMode::Stand, s.last_request, s.mpc_info, s.last_arrival});
      if (s.policy_activated && activation_rows.size() < activation_rows.capacity())
        activation_rows.push_back({t, s.activated_seq, s.activated_request_ns, s.activated_ns});
    }
    if (s.mpc_ticked) {
      if (realtime) arrival_ms.add(1e3 * s.last_arrival_age);
      (s.mpc_ticks == 1 ? mpc_cold : mpc_us).add(s.mpc_info.total_us);
      if (s.mpc_ticks > 1) {
        qp_its.add(s.mpc_info.phases.qp_iterations);
        qp_cold_retries += s.mpc_info.phases.qp_cold_retries;
      }
      if (!s.mpc_info.published) ++reject[s.mpc_info.reason];
      // Adaptive RTI (D-052) and rejection bursts (consecutive rejected solves; >= 3 exceed the stale-policy grace).
      adaptive_extra += s.mpc_info.extra_iterations;
      if (s.mpc_info.extra_iterations > 0) ++(std::strcmp(s.mpc_info.extra_trigger, "gate") == 0 ? adaptive_gate : adaptive_transition);
      if (s.mpc_info.budget_refused) ++adaptive_refused;
      if (s.mpc_info.candidate_restored) ++adaptive_restored;
      if (!s.mpc_info.published) {
        ++rej_run;
        rej_longest = std::max(rej_longest, rej_run);
      } else {
        if (rej_run >= 3) ++rej_bursts;
        rej_run = 0;
      }
      if (s.mpc_info.published) worst_stance_res = std::max(worst_stance_res, s.mpc_info.gate.stance_res_lin);
      if (s.mpc_ticks > 1) gate_us.add(s.mpc_info.gate.gate_us);
      const auto& gg = s.mpc_info.gate;
      for (int k = 0; k < 7; ++k)
        worst_gate[k] = std::max(worst_gate[k], std::array<double, 7>{{gg.initial_state_error, gg.defect_hlin, gg.defect_hang, gg.defect_pos,
                                                                       gg.defect_ori, gg.defect_joint, gg.stance_res_max}}[static_cast<std::size_t>(k)]);
    }
    if (s.policy_ok) {
      const double fz = s.sample.wrench[0](2) + s.sample.wrench[1](2);
      worst_fz_sum = std::max(worst_fz_sum, std::abs(fz - mg) / mg);
      if (out.ok && s.contact[0] && s.contact[1])  // MPC vs WBC normal-force split (double support)
        worst_split = std::max(worst_split, std::abs(s.sample.wrench[0](2) - out.wrench[0](2)));
    }
    if (std::string(s.phase) != "settle") {
      worst_com = std::max(worst_com, (s.com - s.com_ref).norm());
      worst_ori = std::max(worst_ori, s.orientation_error);
    }
    const double tr = out.ok ? (cmd.tau_ff.cwiseAbs().cwiseQuotient(robot.limits().effort)).maxCoeff() : 0.0;
    if (tick > 0 && std::string(s.phase) != "settle") {
      const double r = (cmd.tau_ff - prev_tau_ff).cwiseAbs().maxCoeff() / dt;
      max_tau_rate = std::max(max_tau_rate, r);
      tau_rate.add(r);
    }
    prev_tau_ff = cmd.tau_ff;
    worst_tau = std::max(worst_tau, tr);
    if (print_footholds && s.steps > steps_prev) {  // diagnostics: landed foothold yaw vs the plan (other foot + wz cycle)
      const auto yawOf = [](const pinocchio::SE3& X) { return std::atan2(X.rotation()(1, 0), X.rotation()(0, 0)); };
      const int i = (s.steps - 1) % 2;  // left lands on odd step counts (left swings first)
      const double planned = yawOf(ctl.planner().foothold(1 - i)) + wz * (ccfg.getDouble("gait.t_swing") + ccfg.getDouble("gait.t_double"));
      std::printf("touchdown %d (%s): landed yaw %.3f, planned %.3f, error %.3f rad; base yaw %.3f\n", s.steps, i == 0 ? "left" : "right",
                  yawOf(ctl.planner().foothold(i)), planned, yawOf(ctl.planner().foothold(i)) - planned,
                  std::atan2(2 * (gt.q(6) * gt.q(5) + gt.q(3) * gt.q(4)), 1 - 2 * (gt.q(4) * gt.q(4) + gt.q(5) * gt.q(5))));
    }
    steps_prev = s.steps;
    if (csv)
      std::fprintf(csv, "%.4f,%s,%d,%d,%d,%.4f,%d,%d,%d,%d,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.4f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.4f,%.4f,%.4f,%.4f,%d,%d,%s,%.0f,%.0f,%.3f,%d,%d,%.1f,%.3f,%.4f,%.4f,%.4f,%.4f,%.0f,%.3e,%.3e,%.3e,%.3e,%.3e,%.3e,%d,%.3e,%.3e,%.3e,%.3e,%d,%d,%d,%s,%s,%s\n",
                   t, s.phase, out.ok, s.fallback, s.policy_ok, s.policy_age, s.sample.stance[0], s.sample.stance[1], s.contact[0], s.contact[1],
                   s.com_ref.x(), s.com_ref.y(), s.com_ref.z(), s.com.x(), s.com.y(), s.com.z(), s.orientation_error, s.sample.wrench[0](2),
                   s.sample.wrench[1](2), out.wrench[0](2), out.wrench[1](2), gt.foot_wrench[0](2), gt.foot_wrench[1](2), s.swing_ref[0].z(),
                   s.swing_ref[1].z(), s.sole[0].z(), s.sole[1].z(), s.mpc_ticked, s.mpc_ticked && s.mpc_info.published,
                   s.mpc_ticked ? (s.mpc_info.published ? "-" : s.mpc_info.reason) : "", s.mpc_ticked ? s.mpc_info.total_us : 0.0, out.total_us, tr,
                   gt.other_contacts, s.steps, s.mpc_ticked ? s.mpc_info.gate.cop_margin_mm : 0.0,
                   s.mpc_ticked ? s.mpc_info.gate.friction_use : 0.0,
                   // planned CoP of each foot in world axes relative to its sole point (flat feet): (-tau_y, tau_x) / f_z
                   s.sample.wrench[0](2) > 1.0 ? -s.sample.wrench[0](4) / s.sample.wrench[0](2) : 0.0,
                   s.sample.wrench[0](2) > 1.0 ? s.sample.wrench[0](3) / s.sample.wrench[0](2) : 0.0,
                   s.sample.wrench[1](2) > 1.0 ? -s.sample.wrench[1](4) / s.sample.wrench[1](2) : 0.0,
                   s.sample.wrench[1](2) > 1.0 ? s.sample.wrench[1](3) / s.sample.wrench[1](2) : 0.0,
                   s.mpc_ticked ? s.mpc_info.gate.gate_us : 0.0, s.mpc_ticked ? s.mpc_info.gate.initial_state_error : 0.0,
                   s.mpc_ticked ? s.mpc_info.gate.defect_hlin : 0.0, s.mpc_ticked ? s.mpc_info.gate.defect_hang : 0.0,
                   s.mpc_ticked ? s.mpc_info.gate.defect_pos : 0.0, s.mpc_ticked ? s.mpc_info.gate.defect_ori : 0.0,
                   s.mpc_ticked ? s.mpc_info.gate.defect_joint : 0.0, s.mpc_ticked ? s.mpc_info.gate.defect_stage : -1,
                   s.mpc_ticked ? s.mpc_info.gate.stance_res_max : 0.0, s.mpc_ticked ? s.mpc_info.gate.stance_res_lin : 0.0,
                   s.mpc_ticked ? s.mpc_info.gate.stance_res_ang : 0.0, s.mpc_ticked ? s.mpc_info.gate.cone_violation : 0.0,
                   s.mpc_ticked ? s.mpc_info.gate.defect_group_stage[1] : -1, s.mpc_ticked ? s.mpc_info.gate.defect_group_stage[2] : -1,
                   s.mpc_ticked ? s.mpc_info.gate.defect_group_stage[3] : -1, profile(s.mpc_ticked, s.mpc_info.gate.stage_hang).c_str(),
                   profile(s.mpc_ticked, s.mpc_info.gate.stage_pos).c_str(), profile(s.mpc_ticked, s.mpc_info.gate.stage_ori).c_str());
    simulator.setCommand(cmd);
    simulator.advance(dt);
    if (realtime) {
      timespec done{};
      clock_gettime(CLOCK_MONOTONIC, &done);
      const double used = diffUs(done, woke);
      tick_us.add(used);
      if (diffUs(done, deadline) > 2000.0) ++overruns;  // the next tick starts late
    }
    const auto g = simulator.groundTruth();
    if (g.q(2) >= 0.4) {  // absolute pelvis tilt (angle of the base z axis from vertical), ground truth (D-046): the
      // orientation error above is relative to the plan, which starts at the measured state, so it misses a drift
      const Eigen::Quaterniond qt(g.q(6), g.q(3), g.q(4), g.q(5));  // Pinocchio (x, y, z, w)
      const double tilt = std::acos(std::clamp(qt.normalized().toRotationMatrix()(2, 2), -1.0, 1.0));
      max_tilt = std::max(max_tilt, tilt);
      final_tilt = tilt;
    }
    {
      const Eigen::Index nj = robot.kNj;
      double worst = 0.0;
      for (Eigen::Index j = 0; j < nj; ++j) {
        const double qj = g.q(7 + j), vj = g.v(6 + j);
        const double over = std::max(qj - robot.limits().q_max(j), robot.limits().q_min(j) - qj);
        if (over > 0.0) {
          const double toward = qj > robot.limits().q_max(j) ? vj : -vj;
          jl_vel = std::max(jl_vel, toward);
        }
        if (over > worst) worst = over;
        if (over > jl_max) {
          jl_max = over;
          jl_joint = static_cast<int>(j);
          jl_t = g.t;
        }
      }
      // Plant limit reaction vs the motor on the violated joints (D-051): MuJoCo's range constraint is soft, not a rigid stop.
      simulator.jointLimitTorques(lim_tau);
      for (Eigen::Index j = 0; j < nj; ++j) {
        lim_max = std::max(lim_max, std::abs(lim_tau(j)));
        lim_impulse += std::abs(lim_tau(j)) * dt;
        const double qj = g.q(7 + j);
        const double in = qj > robot.limits().q_max(j) ? -1.0 : (qj < robot.limits().q_min(j) ? 1.0 : 0.0);  // inward direction
        if (in != 0.0) motor_in_impulse += std::max(0.0, in * cmd.tau_ff(j)) * dt;
      }
      if (jl_joint >= 0 && std::abs(g.t - jl_t) < 1e-9) cmd_at_deepest = cmd.tau_ff(jl_joint);
      if (worst > 0.0 && ep_start < 0.0) {
        ep_start = g.t;
        ++episodes;
      }
      if (worst <= 0.0 && ep_start >= 0.0) {
        ep_longest = std::max(ep_longest, g.t - ep_start);
        ep_start = -1.0;
      }
      if (worst > 0.0) ++jl_ticks;
      if (worst > supervisor.settings().position_margin) ++jl_ticks_margin;
      if (!out.ok) ++wbc_reasons[out.reason];
    }
    {  // D-056: ground-truth motion of the soles the controller holds in contact (> 20 ms after the contact started)
      pinocchio::forwardKinematics(robot.model(), sole_data, g.q, g.v);
      for (int i = 0; i < 2; ++i) {
        const bool c = ctl.status().contact[static_cast<std::size_t>(i)];
        if (!c) stance_since[static_cast<std::size_t>(i)] = -1.0;
        else if (stance_since[static_cast<std::size_t>(i)] < 0.0) stance_since[static_cast<std::size_t>(i)] = g.t;
        if (c && g.t - stance_since[static_cast<std::size_t>(i)] > 0.02 && g.t > 1.0) {
          const auto vs = pinocchio::getFrameVelocity(robot.model(), sole_data, robot.soleFrame(static_cast<model::Side>(i)),
                                                      pinocchio::LOCAL_WORLD_ALIGNED);
          sole_speed.add(vs.linear().norm());
          sole_rate.add(vs.angular().norm());
        }
      }
    }
    if (g.other_contacts > 0) {
      ++non_foot;
      for (const auto& pair : simulator.otherContactPairs()) ++other_pairs[pair];
    }
    if (g.q(2) < 0.4) {
      fell = true;
      std::printf("FALL detected at t = %.3f s (base height %.3f m)\n", g.t, g.q(2));
      break;
    }
  }
  if (!mpc_timing_csv.empty()) {
    FILE* f = std::fopen(mpc_timing_csv.c_str(), "w");
    if (!f) throw std::runtime_error("cannot open " + mpc_timing_csv);
    // Times in us. Request path (monotonic): build = request handed over - request start; queue = worker start - handed over;
    // compute = solve done - worker start; handoff = output published - solve done; req_to_pub = output published - request
    // start; arrival = received by the control thread - request start. Phases: CentroidalMpc (MpcPhaseTimes).
    std::fprintf(f, "kind,t,seq,stepping,cold,published,reason,status,iterations,extra,trigger,budget_refused,reseeded,shifted,stance0,"
                    "horizon_swing,transition_near,qp_iterations,deriv_passes,value_passes,gate_passes,sqp_calls,"
                    "build_us,queue_us,compute_us,handoff_us,req_to_pub_us,arrival_us,"
                    "measured_state,shift,plan_sampling,reference_inputs,ocp_config,eval_derivatives,eval_values,linearize,qp_project,"
                    "qp_recreate,qp_pack,qp_solve,qp_unpack,qp_recover,qp_scale,qp_check,line_search,residuals,sqp_logging,sqp_total,gate,"
                    "policy_copy,mpc_total,it0_us,it1_us,it2_us,it3_us,it0_qp,it1_qp,it2_qp,it3_qp,it0_qpsolve,it1_qpsolve,it2_qpsolve,"
                    "it3_qpsolve,restored,request_age_us,predicted_end_us,arrival\n");
    auto us = [](std::int64_t a, std::int64_t b) { return 1e-3 * static_cast<double>(a - b); };
    for (const auto& r : timing_rows) {
      const auto& i = r.info;
      const auto& p = i.phases;
      std::fprintf(f, "req,%.3f,%llu,%d,%d,%d,%s,%s,%d,%d,%s,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f", r.t,
                   static_cast<unsigned long long>(r.rt.seq), r.stepping, i.cold, i.published, i.published ? "-" : i.reason,
                   ocp::toString(i.status), i.iterations, i.extra_iterations, i.extra_trigger[0] ? i.extra_trigger : "-", i.budget_refused,
                   i.reseeded, i.shifted, i.stance0, i.horizon_swing, i.transition_near, p.qp_iterations, p.eval_derivative_passes,
                   p.eval_value_passes, p.gate_passes, p.sqp_calls, us(r.rt.request_published_ns, r.rt.request_ns),
                   us(r.rt.worker_start_ns, r.rt.request_published_ns), us(r.rt.solve_done_ns, r.rt.worker_start_ns),
                   us(r.rt.output_published_ns, r.rt.solve_done_ns), us(r.rt.output_published_ns, r.rt.request_ns),
                   us(r.rt.received_ns, r.rt.request_ns));
      const double ph[] = {p.measured_state, p.shift, p.plan_sampling, p.reference_inputs, p.ocp_config, p.eval_derivatives, p.eval_values,
                           p.linearize, p.qp_project, p.qp_recreate, p.qp_pack, p.qp_solve, p.qp_unpack, p.qp_recover, p.qp_scale,
                           p.qp_check, p.line_search, p.residuals, p.sqp_logging, p.sqp_total, p.gate, p.policy_copy, p.total};
      for (double v : ph) std::fprintf(f, ",%.1f", v);
      for (float v : p.iter_us) std::fprintf(f, ",%.1f", static_cast<double>(v));
      for (int v : p.iter_qp_iterations) std::fprintf(f, ",%d", v);
      for (float v : p.iter_qp_solve_us) std::fprintf(f, ",%.1f", static_cast<double>(v));
      std::fprintf(f, ",%d,%.1f,%.1f,%s\n", i.candidate_restored, i.request_age_us, i.predicted_end_us, mpc::toString(r.arrival));
    }
    for (const auto& a : activation_rows)
      std::fprintf(f, "act,%.3f,%llu,,,,,,,,,,,,,,,,,,,,,,,,,%.1f\n", a.t, static_cast<unsigned long long>(a.seq), us(a.activated_ns, a.request_ns));
    std::fclose(f);
  }
  if (obs_window > 0.0) {  // D-055 summary
    static const char* blk[21] = {"th_x", "th_y", "th_z", "v_x", "v_y", "v_z", "p_x", "p_y", "p_z", "dL_x", "dL_y", "dL_z", "dR_x",
                                  "dR_y", "dR_z", "bg_x", "bg_y", "bg_z", "ba_x", "ba_y", "ba_z"};
    FILE* of = obs_csv.empty() ? nullptr : std::fopen(obs_csv.c_str(), "w");
    if (of) {
      std::fprintf(of, "t0,t1,walk,n_observable");
      for (int i = 0; i < 21; ++i) std::fprintf(of, ",eig%d", i);
      std::fprintf(of, ",weak_directions\n");
    }
    for (int phase = 0; phase < 2; ++phase) {
      int n = 0, min_obs = 99, max_obs = 0;
      Eigen::Matrix<double, 21, 1> worst = Eigen::Matrix<double, 21, 1>::Constant(1e300);
      for (const auto& r : obs_rows) {
        if (r.walk != (phase == 1)) continue;
        ++n;
        const int nobs = static_cast<int>((r.eig.array() >= 1.0).count());
        min_obs = std::min(min_obs, nobs);
        max_obs = std::max(max_obs, nobs);
        worst = worst.cwiseMin(r.eig);
      }
      if (n == 0) continue;
      std::printf("ekf observability (D-055, %s windows of %.2f s: %d): directions with information >= prior: min %d, max %d of 21 | "
                  "smallest eigenvalues (scaled, worst window):", phase ? "walking" : "standing", obs_window, n, min_obs, max_obs);
      for (int i = 0; i < 6; ++i) std::printf(" %.2e", worst(i));
      std::printf("\n");
    }
    for (const auto& r : obs_rows) {  // weak directions of every window: dominant components of eigenvectors with eigenvalue < 1
      std::string weak;
      for (int j = 0; j < 21 && r.eig(j) < 1.0; ++j) {
        char b[160];
        Eigen::Matrix<double, 21, 1> v = r.vec.col(j).cwiseAbs();
        int i0 = 0, i1 = 0;
        v.maxCoeff(&i0);
        v(i0) = 0.0;
        v.maxCoeff(&i1);
        std::snprintf(b, sizeof b, "%s[%.1e: %s %.2f, %s %.2f]", weak.empty() ? "" : " ", r.eig(j), blk[i0], std::abs(r.vec(i0, j)), blk[i1],
                      std::abs(r.vec(i1, j)));
        weak += b;
      }
      if (of) {
        std::fprintf(of, "%.3f,%.3f,%d,%d", r.t0, r.t1, r.walk, static_cast<int>((r.eig.array() >= 1.0).count()));
        for (int i = 0; i < 21; ++i) std::fprintf(of, ",%.4e", r.eig(i));
        std::fprintf(of, ",%s\n", weak.c_str());
      }
    }
    if (!obs_rows.empty()) {
      const auto& r = obs_rows[obs_rows.size() / 2];
      std::printf("ekf observability, window %.2f-%.2f s (%s): weak directions (eigenvalue: two largest components):", r.t0, r.t1,
                  r.walk ? "walking" : "standing");
      for (int j = 0; j < 21 && r.eig(j) < 1.0; ++j) {
        Eigen::Matrix<double, 21, 1> v = r.vec.col(j).cwiseAbs();
        int i0 = 0, i1 = 0;
        v.maxCoeff(&i0);
        v(i0) = 0.0;
        v.maxCoeff(&i1);
        std::printf(" [%.1e: %s %.2f, %s %.2f]", r.eig(j), blk[i0], std::abs(r.vec(i0, j)), blk[i1], std::abs(r.vec(i1, j)));
      }
      std::printf("\n");
    }
    if (of) std::fclose(of);
  }
  if (csv) std::fclose(csv);
  if (eecsv) std::fclose(eecsv);
  if (scsv) std::fclose(scsv);
  if (qcsv) std::fclose(qcsv);
  if (ptcsv) std::fclose(ptcsv);
  if (icsv) std::fclose(icsv);
  if (diag) std::fclose(diag);
  if (hcsv) std::fclose(hcsv);
  const auto& s = ctl.status();
  std::printf("mpc: ticks %ld, published %ld, rejected %ld", s.mpc_ticks, s.mpc_published, s.mpc_ticks - s.mpc_published);
  for (const auto& [r, n] : reject) std::printf(" [%s: %d]", r.c_str(), n);
  std::printf(" | cold start %.1f ms | per tick median %.2f ms, P99 %.2f, max %.2f (lockstep: not fed back to time)\n",
              mpc_cold.max() * 1e-3, mpc_us.pct(0.5) * 1e-3, mpc_us.pct(0.99) * 1e-3, mpc_us.max() * 1e-3);
  if (ctl.planner().settings().responsive_footholds) std::printf("responsive footholds (D-063): largest shift %.3f m\n", s.max_foothold_shift);
  std::printf("torque rate per tick (largest joint, feed-forward): P50 %.0f, P95 %.0f, P99 %.0f, max %.0f N m/s\n", tau_rate.pct(0.5), tau_rate.pct(0.95),
              tau_rate.pct(0.99), max_tau_rate);
  std::printf("qp: interior-point iterations per request mean %.2f, P50 %.0f, P99 %.0f, max %.0f | warm starts solved again cold %ld (D-059)\n",
              qp_its.mean(), qp_its.pct(0.5), qp_its.pct(0.99), qp_its.max(), qp_cold_retries);
  std::printf("adaptive RTI (D-052/D-053, max %d extra, deadline %.0f us from the request, margin %.0f us): extra iterations %ld (ticks triggered by "
              "the gate %ld, by a contact transition %ld), refused by the budget %ld | rejection bursts (>= 3 consecutive) %ld, longest %ld solves | "
              "certified candidates restored %ld\n",
              ccfg.getInt("mpc.adaptive_iterations", 0), ccfg.getDouble("mpc.adaptive_deadline_us", 1e6 * ccfg.getDouble("mpc.policy_delay")),
              ccfg.getDouble("mpc.adaptive_margin_us", 1000.0), adaptive_extra, adaptive_gate, adaptive_transition, adaptive_refused,
              rej_bursts + (rej_run >= 3 ? 1 : 0), rej_longest, adaptive_restored);
  std::printf("policy arrivals (D-053; controller time): on time %ld, late (activated on receipt, <= %.0f ms late) %ld, expired (discarded) %ld, "
              "rejected %ld | inputs dropped %ld\n",
              s.policies_on_time, 1e3 * ccfg.getDouble("mpc.max_policy_lateness", 0.01), s.policies_late, s.policies_expired,
              s.policies_rejected, s.inputs_dropped);
  std::printf("gate (every plan, D-041): time median %.0f us, P99 %.0f, max %.0f | max initial-state error %.1e | max defects: hbar lin %.1e m/s, "
              "hbar ang %.1e m^2/s, base pos %.1e m, ori %.1e rad, joints %.1e rad | max plan stance rows (k >= 1) %.1e m/s\n",
              gate_us.pct(0.5), gate_us.pct(0.99), gate_us.max(), worst_gate[0], worst_gate[1], worst_gate[2], worst_gate[3], worst_gate[4],
              worst_gate[5], worst_gate[6]);
  std::printf("contacts (D-043): mismatch ticks adapted %ld, refused %ld, longest mismatch %.3f s | contact losses %ld, re-contacts %ld | "
              "recoveries %ld | recovery steps (D-044) %ld, max DCM beyond the support polygon %.3f m | standing re-anchor (D-049) net (%.4f, %.4f) m\n",
              s.mismatch_ticks_adapted, s.mismatch_refusals, s.max_mismatch_time, s.contact_losses, s.recontacts, s.recoveries, s.recovery_steps,
              s.max_xi_outside, s.standing_reanchor_shift.x(), s.standing_reanchor_shift.y());
  std::printf("policy: stale ticks %ld (waiting for the first %ld), contact-mode mismatch ticks %ld | MPC sum f_z vs m g max %.2f %% | MPC vs WBC left f_z (double "
              "support) max %.1f N | published stage-0 stance residual max %.2e m/s\n",
              s.stale_ticks, s.waiting_ticks, s.mismatch_ticks, 100.0 * worst_fz_sum, worst_split, worst_stance_res);
  if (realtime)
    std::printf("realtime control tick (estimator + controller + supervisor, no plant; D-053): median %.0f us, P99 %.0f, P99.9 %.0f, max %.0f, "
                "> 1.5 ms: %ld\n", ctl_us.pct(0.5), ctl_us.pct(0.99), ctl_us.pct(0.999), ctl_us.max(),
                static_cast<long>(std::count_if(ctl_us.v.begin(), ctl_us.v.end(), [](double x) { return x > 1500.0; })));
  if (realtime)
    std::printf("realtime: tick work (controller + plant) median %.0f us, P99 %.0f, max %.0f | wake-up lateness median %.0f us, P99 %.0f, "
                "max %.0f | overruns %ld of %ld ticks | MPC policy arrival age median %.1f ms, P99 %.1f, max %.1f | deadline misses %ld, "
                "inputs dropped %ld\n",
                tick_us.pct(0.5), tick_us.pct(0.99), tick_us.max(), wake_late_us.pct(0.5), wake_late_us.pct(0.99), wake_late_us.max(),
                overruns, n_ticks, arrival_ms.pct(0.5), arrival_ms.pct(0.99), arrival_ms.max(), s.deadline_misses, s.inputs_dropped);
  if (estimated) est_err.print();
  if (estimator == "ekf")
    std::printf("ekf rolling-foot updates (D-056): left %ld, right %ld\n", ekf_impl.rollingTicks()[0], ekf_impl.rollingTicks()[1]);
  if (estimator == "ekf")
    std::printf("ekf biases: gyro estimate (%.5f, %.5f, %.5f) rad/s, true (%.5f, %.5f, %.5f) | accel estimate (%.4f, %.4f, %.4f) m/s^2, true (%.4f, "
                "%.4f, %.4f)\n", ekf_impl.gyroBias()(0), ekf_impl.gyroBias()(1), ekf_impl.gyroBias()(2), simulator.biasGyro()(0),
                simulator.biasGyro()(1), simulator.biasGyro()(2), ekf_impl.accelBias()(0), ekf_impl.accelBias()(1), ekf_impl.accelBias()(2),
                simulator.biasAccel()(0), simulator.biasAccel()(1), simulator.biasAccel()(2));
  if (use_safety) {
    printSafety(supervisor);
    std::printf("checkpoints: %ld ticks without a controller (invalid observation or state)", loop.skippedTicks());
    if (estimated)
      std::printf(" | KF: accepted %ld, rejected %ld (last: %s), decomposition failures %ld, gated feet %ld + %ld, max NIS %.1f, valid %d",
                  est->status().accepted, est->status().rejected_count, est->status().rejected[0] ? est->status().rejected : "-",
                  est->status().decomposition_failures, est->status().gated[0], est->status().gated[1], est->status().max_nis, est->status().valid);
    if (estimated)
      std::printf(" | extrapolations %ld (refused %ld, last %.1f ms, velocity std %.3f m/s)", est->status().extrapolations,
                  est->status().extrapolation_refusals, 1e3 * est->status().last_extrapolation, est->status().extrapolated_velocity_std);
    std::printf("\n");
  }
  else std::printf("safety: DISABLED (--no-safety)\n");
  if (watcher) watcher->print();
  if (motors) motors->print();
  std::printf("wbc: failures %ld, fallback ticks %ld | latency median %.0f us, P99 %.0f, max %.0f | max |tau|/effort %.2f | max feed-forward torque rate %.0f N m/s\n",
              s.wbc_failures, s.fallback_ticks, wbc_us.pct(0.5), wbc_us.pct(0.99), wbc_us.max(), worst_tau, max_tau_rate);
  reg_stats.print();
  std::printf("joint limits (ground truth, D-051): deepest violation %.3f rad (%s at %.3f s), ticks beyond the limit %ld, beyond limit + %.2f "
              "rad %ld, largest velocity toward a violated limit %.2f rad/s | WBC failure reasons:",
              jl_max, jl_joint >= 0 ? robot.jointNames()[static_cast<std::size_t>(jl_joint)].c_str() : "-", jl_t, jl_ticks,
              supervisor.settings().position_margin, jl_ticks_margin, jl_vel);
  for (const auto& [r, n] : wbc_reasons) std::printf(" [%s: %d]", r.c_str(), n);
  std::printf("\n");
  if (ep_start >= 0.0) ep_longest = std::max(ep_longest, simulator.groundTruth().t - ep_start);
  std::printf("joint-limit episodes (D-051): %ld, longest %.3f s (beyond the URDF range) | plant range-limit torque max %.1f N m, impulse %.2f N m s | "
              "motor feed-forward torque inward on violated joints, impulse %.2f N m s | plant share of the inward impulse %.0f %% | commanded "
              "torque on the deepest joint at its deepest %.1f N m | WBC recovery rows %d (last tick)\n",
              episodes, ep_longest, lim_max, lim_impulse, motor_in_impulse,
              lim_impulse + motor_in_impulse > 0.0 ? 100.0 * lim_impulse / (lim_impulse + motor_in_impulse) : 0.0, cmd_at_deepest,
              ctl.status().joint_recovery_rows);
  std::printf("stance soles (ground truth, D-056; > 20 ms after contact, t > 1 s): speed median %.4f, P99 %.4f, max %.4f m/s | angular rate median "
              "%.3f, P99 %.3f, max %.3f rad/s\n", sole_speed.pct(0.5), sole_speed.pct(0.99), sole_speed.max(), sole_rate.pct(0.5),
              sole_rate.pct(0.99), sole_rate.max());
  std::printf("tracking (after settle): max CoM error %.4f m, max pelvis orientation error %.3f rad | steps %d%s | non-foot contact ticks %ld",
              worst_com, worst_ori, s.steps, s.late_touchdown_timeout ? " (late touchdown timeout)" : "", non_foot);
  std::printf(" | pelvis tilt (ground truth, before any fall): max %.3f rad, final %.3f rad", max_tilt, final_tilt);
  for (const auto& [p, n] : other_pairs) std::printf(" [%s: %d]", p.c_str(), n);
  const auto g = simulator.groundTruth();
  const Eigen::Quaterniond qb(g.q(6), g.q(3), g.q(4), g.q(5));  // Pinocchio (x, y, z, w)
  const Eigen::Matrix3d Rb = qb.toRotationMatrix();
  std::printf("\nt %.3f s | base (%.4f, %.4f, %.4f), yaw %.3f rad, base speed %.3f m/s | planner mode %s | %s | wall %.1f s\n", g.t, g.q(0),
              g.q(1), g.q(2), std::atan2(Rb(1, 0), Rb(0, 0)), g.v.head<2>().norm(),
              ctl.planner().mode() == planning::GaitMode::Stand ? "stand" : "stepping", fell ? "FELL" : "standing",
              std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count());
  simulator.closeLog();
  return fell ? 1 : 0;
}
