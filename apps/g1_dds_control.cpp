// g1_dds_control: the MPC + WBC controller over Unitree's DDS topics (M12), against g1_dds_plant. LOOPBACK ONLY: the command
// channel refuses every other interface and the robot's domain; there is no hardware option (PLAN §13, D-067).
//   g1_dds_control [--domain 77] [--duration 20] [--vx V --vy V --wz V] [--walk-at 2] [--wbc-config F] [--mpc-config F]
//                  [--config simulation.conf] [--set section.key=value ...] [--cpu-rt C] [--cpu-mpc C] [--cpu-writer C]
//                  [--torque-fraction 1.0] [--kill-at T] [--stall-at T MS] [--csv FILE] [--envelope FILE]
//   g1_dds_control --deployment DIR [--duration S] [--vx ...]   a frozen configuration (humanoid_hw/deployment.hpp): verified
//                  against its manifest, no configuration file or override accepted
// No simulator is linked and no ground truth exists here: the estimator starts from the encoders and the IMU (position from
// the standing feet on z = 0, zero velocity). Time is the host's monotonic clock from the first control tick.
#include "dds_common.hpp"
#include "estimator_config.hpp"
#include "humanoid_common/config.hpp"
#include "humanoid_common/motor_law.hpp"
#include "humanoid_controllers/control_loop.hpp"
#include "humanoid_controllers/mpc_wbc_controller.hpp"
#include "humanoid_hw/dds_robot_io.hpp"
#include "humanoid_hw/deployment.hpp"
#include "humanoid_model/robot_model.hpp"
#include "safety_app.hpp"

#include <pinocchio/algorithm/frames.hpp>

#include <pthread.h>

#include <algorithm>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <exception>
#include <stdexcept>
#include <string>
#include <vector>

using namespace hc;

namespace {
struct TickRow {  // --csv, written after the run
  double t = 0, lateness_us = 0, age_ms = 0, work_us = 0, tilt = 0, height = 0, torque_ratio = 0;
  int mode = 0, armed = 0, wbc_ok = 0;
  unsigned supervisor_faults = 0, certifier_faults = 0;
  long late_policies = 0, rejected_policies = 0;
};
volatile std::sig_atomic_t interrupted = 0;  // SIGINT, SIGTERM: leave the loop; DdsRobotIO then ends with damping
}  // namespace

int main(int argc, char** argv) try {
  const std::string dir = HC_G1_CONFIG_DIR;
  std::string wbc_config = dir + "/wbc_weighted.conf", mpc_config = dir + "/mpc.conf", robot_config = dir + "/simulation.conf", csv_path, envelope_path, deployment_dir;
  std::vector<std::string> overrides;
  int domain = 77, cpu_rt = -1, cpu_mpc = -1, cpu_writer = -1;
  double duration = 20.0, vx = 0.0, vy = 0.0, wz = 0.0, torque_fraction = 1.0, kill_at = -1.0, stall_at = -1.0, stall_ms = 0.0;
  bool walk = false, configured = false;  // configured: a configuration file or an override was given
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (++i >= argc) throw std::runtime_error(a + " needs a value");
      return argv[i];
    };
    if (a == "--domain") domain = std::stoi(next());
    else if (a == "--duration") duration = std::stod(next());
    else if (a == "--vx") vx = std::stod(next()), walk = true;
    else if (a == "--vy") vy = std::stod(next()), walk = true;
    else if (a == "--wz") wz = std::stod(next()), walk = true;
    else if (a == "--wbc-config") wbc_config = next(), configured = true;
    else if (a == "--mpc-config") mpc_config = next(), configured = true;
    else if (a == "--config") robot_config = next(), configured = true;
    else if (a == "--set") overrides.push_back(next()), configured = true;
    else if (a == "--deployment") deployment_dir = next();
    else if (a == "--envelope") envelope_path = next();
    else if (a == "--csv") csv_path = next();
    else if (a == "--cpu-rt") cpu_rt = std::stoi(next());
    else if (a == "--cpu-mpc") cpu_mpc = std::stoi(next());
    else if (a == "--cpu-writer") cpu_writer = std::stoi(next());
    else if (a == "--torque-fraction") torque_fraction = std::stod(next()), configured = true;
    else if (a == "--kill-at") kill_at = std::stod(next());        // the control thread stops computing (writes no more)
    else if (a == "--stall-at") stall_at = std::stod(next()), stall_ms = std::stod(next());  // one late tick
    else throw std::runtime_error("unknown option " + a);
  }
  const bool deployed = !deployment_dir.empty();
  if (deployed && configured) throw std::runtime_error("--deployment is a frozen configuration: no --config, --set or --torque-fraction with it");
  if (deployed) robot_config = deployment_dir + "/robot.conf", wbc_config = deployment_dir + "/wbc.conf", mpc_config = deployment_dir + "/mpc.conf";
  common::Config rcfg = common::Config::fromFile(robot_config);
  common::Config cfg = common::Config::fromFile(wbc_config);
  cfg.merge(common::Config::fromFile(mpc_config));
  for (const auto& o : overrides) {
    const auto eq = o.find('=');
    if (eq == std::string::npos) throw std::runtime_error("--set expects section.key=value, got " + o);
    cfg.set(o.substr(0, eq), o.substr(eq + 1));
    std::printf("# override: %s\n", o.c_str());
  }
  const model::RobotModel robot((deployed ? deployment_dir : std::string(HC_G1_DESCRIPTION_DIR)) + "/" + rcfg.getString("robot.urdf"), rcfg.getDouble("robot.armature"));
  const Eigen::VectorXd q_nominal =
      robot.standingConfiguration(rcfg.getDouble("standing.hip_pitch"), rcfg.getDouble("standing.knee"), rcfg.getDouble("standing.shoulder_roll"));
  const auto& lim = robot.limits();
  hw::Deployment deployment;
  if (deployed) {
    deployment = hw::loadDeployment(deployment_dir, robot.jointNames(), lim.q_min, lim.q_max, lim.v_max, lim.effort);
    rcfg = deployment.robot;
    cfg = deployment.controller;
    const double limit[3] = {rcfg.getDouble("task.max_vx"), rcfg.getDouble("task.max_vy"), rcfg.getDouble("task.max_wz")}, asked[3] = {vx, vy, wz};
    for (int i = 0; i < 3; ++i)
      if (!(std::abs(asked[i]) <= limit[i])) throw std::runtime_error("the deployment covers |vx| <= " + std::to_string(limit[0]) + ", |vy| <= " + std::to_string(limit[1]) +
                                                                     " m/s, |wz| <= " + std::to_string(limit[2]) + " rad/s");
    std::printf("# deployment %s: every file as in its manifest, id %s\n", deployment_dir.c_str(), deployment.id.c_str());
  }

  // The controller, as in g1_mpc_sim --realtime.
  controllers::MpcWbcController ctl(robot, cfg, q_nominal);
  ctl.own_fallback = false;  // the supervisor decides the fallback (D-035)
  ctl.use_policy_references = cfg.getBool("mpc.use_policy_references", true);
  ctl.use_policy_feedforward = cfg.getBool("mpc.use_policy_feedforward", true);
  ctl.setWorkerCpu(cpu_mpc);
  ctl.setScheduler(controllers::MpcScheduler::Realtime);
  ctl.setGait(walk ? planning::GaitMode::Walk : planning::GaitMode::Stand, vx, vy, wz);
  estimation::ErrorStateEkf ekf(robot, ekfSettings(cfg));
  safety::SafetySupervisor supervisor(lim.effort, lim.q_min, lim.q_max, lim.v_max, safetySettings(cfg));
  controllers::ControlLoop<controllers::MpcWbcController> loop(ctl, &ekf, &supervisor, robot.model().nq, robot.model().nv, robot.kNj);

  // The link and the certifier's envelope. SIMULATION values: the URDF's limits and the software's own gain bounds. A
  // deployment needs its own, conservative ones.
  hw::DdsRobotIOSettings io_settings;
  io_settings.domain = domain;
  io_settings.writer_cpu = cpu_writer;
  const std::vector<int> slots = hw::slotsOf(robot.jointNames());
  for (std::size_t j = 0; j < slots.size(); ++j) {
    const auto i = static_cast<Eigen::Index>(j);
    const double margin = supervisor.settings().position_margin;
    io_settings.certifier.limits[static_cast<std::size_t>(slots[j])] = {
        true, static_cast<float>(lim.q_min(i) - margin), static_cast<float>(lim.q_max(i) + margin), static_cast<float>(lim.v_max(i)),
        static_cast<float>(torque_fraction * lim.effort(i)), static_cast<float>(supervisor.settings().kp_hold), static_cast<float>(supervisor.settings().kd_hold)};
  }
  io_settings.certifier.max_torque_step = 1.0;
  io_settings.certifier.max_tilt_rad = supervisor.settings().max_tilt;
  if (deployed) io_settings.certifier = deployment.certifier;
  io_settings.receiver.mode_machine = io_settings.certifier.mode_machine;
  hw::DdsRobotIO io(robot.jointNames(), lim.q_min, lim.q_max, io_settings);

  if (cpu_rt >= 0) {
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(static_cast<std::size_t>(cpu_rt), &set);
    if (pthread_setaffinity_np(pthread_self(), sizeof set, &set) != 0) throw std::runtime_error("cannot pin the control thread");
  }
  // Wait for a steady stream, then initialize from it.
  common::RobotObservation obs;
  obs.joints.resize(robot.kNj);
  std::int64_t start = hw::monotonicNs();
  while (io.link().timing.used < 100 || !io.read(obs)) {
    if (hw::monotonicNs() - start > 20000000000) {
      std::printf("no usable state stream: %ld messages, last faults: %s\n", io.link().timing.received, hw::describeStateFaults(io.link().faults).c_str());
      return 1;
    }
    apps::sleepUntil(hw::monotonicNs() + 2000000);
  }
  std::printf("# state stream: %.1f messages per s, tick rate %.1f per s\n", 1e3 / io.link().timing.mean_interval_ms, io.link().timing.ticks_per_second);
  common::RobotState init;
  init.valid = true;
  init.q = pinocchio::neutral(robot.model());
  init.v = Eigen::VectorXd::Zero(robot.model().nv);
  init.q.segment<4>(3) << obs.imu.quat_wxyz(1), obs.imu.quat_wxyz(2), obs.imu.quat_wxyz(3), obs.imu.quat_wxyz(0);
  init.q.tail(robot.kNj) = obs.joints.q;
  {
    pinocchio::Data data(robot.model());
    pinocchio::framesForwardKinematics(robot.model(), data, init.q);
    const double left = data.oMf[robot.soleFrame(model::Side::Left)].translation().z(), right = data.oMf[robot.soleFrame(model::Side::Right)].translation().z();
    if (std::abs(left - right) > 0.02) {
      std::printf("the soles differ by %.0f mm in height: not standing on both feet, refusing to start\n", 1e3 * std::abs(left - right));
      return 1;
    }
    init.q(2) = -0.5 * (left + right);
  }
  ctl.initialize(init);
  io.read(obs);
  const std::int64_t t0 = hw::monotonicNs() + 4000000;  // the first tick
  obs.t_ns -= t0;
  ekf.reset(init.q.head<3>(), Eigen::Vector3d::Zero(), obs);

  common::MotorCommand cmd;
  cmd.resize(robot.kNj);
  const auto n_ticks = static_cast<long>(std::lround(duration / 0.002));
  const auto capacity = static_cast<std::size_t>(n_ticks) + 16;
  apps::Samples age(capacity), work(capacity), late(capacity), arrival(capacity);
  long overruns = 0, ticks = 0, dead_ticks = 0, seen_policies = 0;
  double t_not_armed = -1.0, t_supervisor = -1.0;
  std::vector<TickRow> rows;
  rows.reserve(capacity);
  long missed = 0, without_state = 0;
  Eigen::VectorXd tau(robot.kNj), tau_before(robot.kNj);
  struct Peaks {  // --envelope: what nominal operation asks of each joint, as the certifier sees it
    Eigen::VectorXd torque, step, feedforward, velocity, kp, kd, beyond;
  } peak;
  for (Eigen::VectorXd* v : {&peak.torque, &peak.step, &peak.feedforward, &peak.velocity, &peak.kp, &peak.kd}) v->setZero(robot.kNj);
  peak.beyond.setConstant(robot.kNj, -1e9);
  const Eigen::VectorXd no_limit = Eigen::VectorXd::Constant(robot.kNj, 1e9);
  bool have_before = false;
  // Tick pacing: on the first state that arrives 1.5 to 3 ms after the previous tick; without one, at 3 ms (the link's
  // problem then reaches the supervisor). Controller time counts 2 ms periods of a clock that slowly follows the arrivals:
  // whole periods that went by are skipped, never run back to back on a clock that lags the observations.
  std::int64_t previous = hw::monotonicNs(), tick_clock = 0;  // tick_clock: the estimated host time of tick 0
  long k = -1;
  std::signal(SIGINT, [](int) { interrupted = 1; });
  std::signal(SIGTERM, [](int) { interrupted = 1; });
  io.requestArm();
  while (!interrupted) {
    const bool on_state = io.waitForState(previous + 1500000, previous + 3000000);
    if (stall_at >= 0.0 && k >= std::lround(stall_at / 0.002)) {
      apps::sleepUntil(hw::monotonicNs() + static_cast<std::int64_t>(1e6 * stall_ms));
      stall_at = -1.0;
    }
    const std::int64_t start_ns = hw::monotonicNs();
    if (k < 0) {
      k = 0;
      tick_clock = start_ns;
    } else {
      const std::int64_t error = start_ns - (tick_clock + (k + 1) * 2000000);
      const long skipped = std::max(0L, std::lround(static_cast<double>(error) / 2e6));
      k += 1 + skipped;
      missed += skipped;
      tick_clock += (error - skipped * 2000000) / 50;
      late.add(1e-3 * static_cast<double>(start_ns - previous) - 2000.0);
    }
    const double lateness = 1e-3 * static_cast<double>(start_ns - previous) - 2000.0;
    previous = start_ns;
    if (k >= n_ticks) break;
    if (!on_state) ++without_state;
    const double t = 0.002 * static_cast<double>(k);
    if (kill_at >= 0.0 && t >= kill_at) break;
    const std::int64_t t_read = hw::monotonicNs();
    if (!io.read(obs)) continue;
    age.add(1e-6 * static_cast<double>(t_read - obs.t_ns));
    obs.t_ns -= t0;
    const double now = 1e-9 * static_cast<double>(t_read - t0);
    loop.tick(t, now, obs, nullptr, cmd);
    io.write(cmd);
    const std::int64_t done = hw::monotonicNs();
    work.add(1e-3 * static_cast<double>(done - t_read));
    if (done > start_ns + 2000000) ++overruns;
    ++ticks;
    common::motorTorque(cmd, obs.joints.q, obs.joints.dq, no_limit, tau);
    if (io.writerStatus().armed && supervisor.status().mode <= safety::Mode::Degraded) {
      peak.torque = peak.torque.cwiseMax(tau.cwiseAbs());
      if (have_before) peak.step = peak.step.cwiseMax((tau - tau_before).cwiseAbs());
      peak.feedforward = peak.feedforward.cwiseMax(cmd.tau_ff.cwiseAbs());
      peak.velocity = peak.velocity.cwiseMax(cmd.dq_des.cwiseAbs());
      peak.kp = peak.kp.cwiseMax(cmd.kp);
      peak.kd = peak.kd.cwiseMax(cmd.kd);
      for (Eigen::Index i = 0; i < robot.kNj; ++i)
        if (cmd.kp(i) > 0.0) peak.beyond(i) = std::max({peak.beyond(i), cmd.q_des(i) - lim.q_max(i), lim.q_min(i) - cmd.q_des(i)});
      tau_before = tau;
      have_before = true;
    } else {
      have_before = false;
    }
    if (!csv_path.empty()) {
      const auto& q = loop.state().q;
      rows.push_back({t, lateness, 1e-6 * static_cast<double>(t_read - t0 - obs.t_ns), 1e-3 * static_cast<double>(done - t_read),
                      std::acos(std::clamp(1.0 - 2.0 * (q(3) * q(3) + q(4) * q(4)), -1.0, 1.0)), q(2), (tau.array() / lim.effort.array()).abs().maxCoeff(),
                      static_cast<int>(supervisor.status().mode), io.writerStatus().armed, ctl.status().wbc_ok, supervisor.status().faults,
                      io.writerStatus().last_faults, ctl.status().policies_late, ctl.status().policies_rejected});
    }
    const auto& s = ctl.status();
    const long policies = s.policies_on_time + s.policies_late;
    if (policies != seen_policies) arrival.add(1e3 * s.last_arrival_age);
    seen_policies = policies;
    if (t_supervisor < 0.0 && supervisor.status().mode >= safety::Mode::Fallback) t_supervisor = t;
    const bool armed = io.writerStatus().armed;
    if (k > 10 && !armed && t_not_armed < 0.0) t_not_armed = t;
    if (k > 10 && !armed && ++dead_ticks > 500) break;  // 1 s of damping: over
  }
  if (kill_at >= 0.0) {
    std::printf("# control thread stopped at %.3f s\n", kill_at);
    apps::sleepUntil(hw::monotonicNs() + 1000000000);  // the writer is on its own
  }
  if (!csv_path.empty()) {
    std::FILE* f = std::fopen(csv_path.c_str(), "w");
    if (!f) throw std::runtime_error("cannot write " + csv_path);
    std::fprintf(f, "t,lateness_us,age_ms,work_us,tilt,height,torque_ratio,mode,armed,wbc_ok,supervisor_faults,certifier_faults,late,rejected\n");
    for (const TickRow& x : rows)
      std::fprintf(f, "%.3f,%.0f,%.3f,%.0f,%.4f,%.4f,%.3f,%d,%d,%d,0x%x,0x%x,%ld,%ld\n", x.t, x.lateness_us, x.age_ms, x.work_us, x.tilt, x.height, x.torque_ratio, x.mode,
                   x.armed, x.wbc_ok, x.supervisor_faults, x.certifier_faults, x.late_policies, x.rejected_policies);
    std::fclose(f);
  }
  if (!envelope_path.empty()) {
    std::FILE* f = std::fopen(envelope_path.c_str(), "w");
    if (!f) throw std::runtime_error("cannot write " + envelope_path);
    std::fprintf(f, "joint,effort,torque,torque_step,feedforward,target_velocity,kp,kd,target_beyond_range\n");
    for (Eigen::Index i = 0; i < robot.kNj; ++i)
      std::fprintf(f, "%s,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g\n", robot.jointNames()[static_cast<std::size_t>(i)].c_str(), lim.effort(i), peak.torque(i), peak.step(i),
                   peak.feedforward(i), peak.velocity(i), peak.kp(i), peak.kd(i), peak.beyond(i));
    std::fclose(f);
  }
  const hw::WriterStatus w = io.writerStatus();
  const hw::LinkStatus link = io.link();
  const auto& s = ctl.status();
  std::printf("control result: %ld ticks | base at x %.3f y %.3f z %.3f m (estimate) | steps %d | commands certified %ld, damped %ld", ticks, loop.state().q(0),
              loop.state().q(1), loop.state().q(2), s.steps, w.certified, w.damped);
  if (t_not_armed >= 0.0) std::printf(" | certifier disarmed at %.3f s", t_not_armed);
  std::printf(" (%s)\n", hw::describeCommandFaults(w.latched_faults).c_str());
  printSafety(supervisor);
  if (t_supervisor >= 0.0) std::printf("supervisor left nominal operation at %.3f s\n", t_supervisor);
  std::printf("mpc: policies on time %ld, late %ld, expired %ld, rejected %ld | WBC failures %ld | control ticks that overran 2 ms: %ld, skipped %ld, without a new state %ld\n", s.policies_on_time,
              s.policies_late, s.policies_expired, s.policies_rejected, s.wbc_failures, overruns, missed, without_state);
  std::printf("link: %ld states received, %ld rejected, %ld ticks skipped, longest gap %.2f ms\n", link.timing.received, link.timing.rejected, link.timing.skipped_ticks,
              link.timing.max_interval_ms);
  age.print("age of the observation when read", "ms");
  work.print("control tick (read to write)", "us");
  late.print("control period minus 2 ms", "us");
  arrival.print("policy arrival after its state", "ms");
  std::printf("write() to the return of the DDS write: longest %.0f us\n", 1e-3 * static_cast<double>(w.max_write_to_wire_ns));
  return t_not_armed >= 0.0 ? 3 : 0;
} catch (const std::exception& e) {
  std::fprintf(stderr, "%s: %s\n", argv[0], e.what());
  return 1;
}
