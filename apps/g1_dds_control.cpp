// g1_dds_control: the MPC + WBC controller over Unitree's DDS topics (M12), against g1_dds_plant on loopback; in the robot build
// also on the robot (D-074).
//   g1_dds_control --deployment DIR [task] [run]     a frozen configuration (humanoid_hw/deployment.hpp): verified against its
//                                                    manifest, no configuration file or override accepted
//   ROBOT BUILD ONLY (HC_ROBOT_NETWORK, preset robot; humanoid_hw/launch_gate.hpp):
//   g1_dds_control --hardware --interface IFACE --deployment DIR [task] [--duration S] [--log P] [--dry-run]   THE ROBOT, domain 0
//   g1_dds_control --rehearsal [--domain 77] --deployment DIR [task] [--duration S] [--log P] [--dry-run]     the same path, loopback
//     Before anything can be sent, a launch gate: IFACE up with an address in 192.168.123.0/24 (checked before DDS); then the
//     ownership conditions of stage 2a (stream, revision, ankle mode, nobody else on rt/lowcmd by discovery and by traffic, the
//     robot's motion controller released) and this controller's start conditions, holding for 2 s; then the operator types a
//     code and the deployment's id. Only then is the command writer created (DdsRobotIO, with a RobotLink). After that, other
//     writers are watched by discovery only (DdsRobotIO, 10 Hz): our own messages cannot be told from another's by content.
//     No --config, --set, --torque-fraction, fault injection, --mpc-cpus or --domain; at most 120 s; stdin a terminal.
//     --dry-run: the gate up to READY, then the end; no writer is ever created. Only for the stages of
//     docs/HARDWARE_COMMISSIONING.md that name this program, the robot in its support.
//   g1_dds_control [--wbc-config F] [--mpc-config F] [--config simulation.conf] [--set section.key=value ...]
//                  [--torque-fraction 1.0] [task] [run]
// task: [--vx V --vy V --wz V | --step] [--walk-at T] [--stop-at T]   stands until walk-at, stops walking at stop-at
// run:  [--domain 77] [--duration 20] [--cpu-rt C] [--cpu-mpc C] [--mpc-cpus A-B] [--cpu-writer C] [--mlock] [--log PREFIX] [--envelope FILE]
//       faults, for tests: [--kill-at T] [--stall-at T MS] [--inject nan|torque|gain|position T]
// --log writes PREFIX.ticks.csv, .mpc.csv, .states.csv, .wire.csv after the run (scripts/hw_timing_report.py reads them).
// No simulator is linked and no ground truth exists here: the estimator starts from the encoders and the IMU (position from
// the standing feet on z = 0, zero velocity). One clock: controller time, observation times and the supervisor's clock all
// count from the first slot of the arrival schedule (humanoid_hw/tick_pacer.hpp) on the host's monotonic clock.
#include "dds_common.hpp"
#include "estimator_config.hpp"
#include "humanoid_common/config.hpp"
#include "humanoid_common/motor_law.hpp"
#include "humanoid_controllers/control_loop.hpp"
#include "humanoid_controllers/mpc_wbc_controller.hpp"
#include "humanoid_hw/dds_robot_io.hpp"
#include "humanoid_hw/deployment.hpp"
#include "humanoid_hw/launch_gate.hpp"
#if HC_ROBOT_NETWORK
#include "humanoid_hw/ownership_monitor.hpp"
#endif
#include "humanoid_hw/tick_pacer.hpp"
#include "humanoid_model/robot_model.hpp"
#include "safety_app.hpp"

#include <pinocchio/algorithm/frames.hpp>

#include <pthread.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <atomic>
#include <exception>
#include <iostream>
#include <optional>
#include <random>
#include <stdexcept>
#include <thread>
#include <string>
#include <vector>

using namespace hc;

namespace {
struct TickRow {  // --log, written after the run
  hw::TickPacer::Tick tick;
  double now = 0, wake_us = 0, work_us = 0, wbc_us = 0, tilt = 0, height = 0, torque_ratio = 0;
  std::int64_t start_ns = 0, done_ns = 0;
  hw::StateRecord state;
  std::uint64_t new_states = 0, command = 0;  // new_states: usable states received since the last tick (0: none new, 1, more: overwritten)
  int mode = 0, armed = 0, wbc_ok = 0;
  unsigned supervisor_faults = 0, certifier_faults = 0;
  long late_policies = 0, rejected_policies = 0;
  hw::ThreadCounters thread;
};
// Start conditions [rad, rad, rad/s]: what the acceptance runs start from, with room for their sensor noise and biases.
constexpr double kStartPosture = 0.10, kStartTilt = 0.10, kStartVelocity = 0.5;
constexpr double kMaxCpuPressure = 2.0;  // [%]
constexpr double kMaxMemoryPressure = 2.0;  // [%] not calibrated by a measurement yet: the same bound as the CPU's (D-073)
// The share of the last 10 s in which some task waited for a CPU, or stalled on memory (Linux pressure stall information).
double pressure(const char* path) {
  double v = -1.0;
  if (std::FILE* f = std::fopen(path, "r")) {
    if (std::fscanf(f, "some avg10=%lf", &v) != 1) v = -1.0;
    std::fclose(f);
  }
  return v;
}
volatile std::sig_atomic_t interrupted = 0;  // SIGINT, SIGTERM: leave the loop; DdsRobotIO then ends with damping
// The operator's confirmation (--hardware, --rehearsal): read by a thread that is never joined (blocked in getline).
std::atomic<bool> g_asked{false}, g_confirmed{false};
std::vector<std::string> g_lines;  // written before the reader starts
}  // namespace

int main(int argc, char** argv) try {
  const std::string dir = HC_G1_CONFIG_DIR;
  std::string wbc_config = dir + "/wbc_weighted.conf", mpc_config = dir + "/mpc.conf", robot_config = dir + "/simulation.conf", log_prefix, envelope_path, deployment_dir, inject;
  std::vector<std::string> overrides;
  int domain = 77, cpu_rt = -1, cpu_mpc = -1, cpu_writer = -1;
  std::vector<int> mpc_cpus;
  double duration = 20.0, vx = 0.0, vy = 0.0, wz = 0.0, torque_fraction = 1.0, kill_at = -1.0, stall_at = -1.0, stall_ms = 0.0, inject_at = -1.0, walk_at = 0.0, stop_at = -1.0;
  bool walk = false, step = false, lock_memory = false, configured = false;  // configured: a configuration file or an override was given
  bool hardware = false, rehearsal = false, dry_run = false, domain_given = false, faults_given = false, iface_given = false;
  std::string iface = "lo";
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (++i >= argc) throw std::runtime_error(a + " needs a value");
      return argv[i];
    };
    if (a == "--domain") domain = std::stoi(next()), domain_given = true;
    else if (a == "--hardware") hardware = true;
    else if (a == "--rehearsal") rehearsal = true;
    else if (a == "--interface") iface = next(), iface_given = true;
    else if (a == "--dry-run") dry_run = true;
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
    else if (a == "--log") log_prefix = next();
    else if (a == "--step") step = true;
    else if (a == "--walk-at") walk_at = std::stod(next());
    else if (a == "--stop-at") stop_at = std::stod(next());
    else if (a == "--mlock") lock_memory = true;
    else if (a == "--inject") inject = next(), inject_at = std::stod(next()), faults_given = true;
    else if (a == "--cpu-rt") cpu_rt = std::stoi(next());
    else if (a == "--cpu-mpc") cpu_mpc = std::stoi(next());
    else if (a == "--mpc-cpus") {  // A-B: the MPC worker on any of these CPUs
      const std::string v = next();
      const auto dash = v.find('-');
      const int lo = std::stoi(v.substr(0, dash)), hi = dash == std::string::npos ? lo : std::stoi(v.substr(dash + 1));
      if (lo < 0 || hi < lo) throw std::runtime_error("--mpc-cpus A-B");
      for (int c = lo; c <= hi; ++c) mpc_cpus.push_back(c);
    }
    else if (a == "--cpu-writer") cpu_writer = std::stoi(next());
    else if (a == "--torque-fraction") torque_fraction = std::stod(next()), configured = true;
    else if (a == "--kill-at") kill_at = std::stod(next()), faults_given = true;  // the control thread stops computing (writes no more)
    else if (a == "--stall-at") stall_at = std::stod(next()), stall_ms = std::stod(next()), faults_given = true;  // one late tick
    else throw std::runtime_error("unknown option " + a);
  }
  const bool deployed = !deployment_dir.empty();
  if (deployed && configured) throw std::runtime_error("--deployment is a frozen configuration: no --config, --set or --torque-fraction with it");
#if !HC_ROBOT_NETWORK
  if (hardware || rehearsal) throw std::runtime_error("this build cannot reach the robot's network (built without HC_ROBOT_NETWORK; preset robot)");
#endif
  if (hardware && rehearsal) throw std::runtime_error("either --hardware or --rehearsal");
  if (hardware && !iface_given) throw std::runtime_error("--hardware needs --interface IFACE: there is no default");
  if (!hardware && iface_given) throw std::runtime_error("--interface only with --hardware: a simulation uses lo");
  if (dry_run && !(hardware || rehearsal)) throw std::runtime_error("--dry-run only with --hardware or --rehearsal");
  {
    hw::ControllerRequest request;
    request.hardware = hardware || rehearsal;
    request.robot = hardware;
    request.deployment = deployed;
    request.configured = configured;
    request.fault_injection = faults_given;
    request.domain_given = domain_given;
    request.mpc_cpus = !mpc_cpus.empty();
    request.terminal = dry_run || isatty(STDIN_FILENO);
    request.duration_s = duration;
    if (const char* why = hw::robotRunRefusal(request)) throw std::runtime_error(why);
  }
  // The robot's network, checked before anything joins DDS (launch_gate.hpp).
  std::optional<hw::RobotNetwork> network;
#if HC_ROBOT_NETWORK
  if (hardware || rehearsal) network.emplace(hw::openRobotNetwork(iface, rehearsal, domain));
#endif
  if (network) domain = network->domain(), iface = network->interface();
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
  if (!mpc_cpus.empty()) ctl.setWorkerCpus(mpc_cpus);
  ctl.setScheduler(controllers::MpcScheduler::Realtime);
  const planning::GaitMode moving = walk ? planning::GaitMode::Walk : step ? planning::GaitMode::StepInPlace : planning::GaitMode::Stand;
  ctl.setGait(walk_at > 0.0 ? planning::GaitMode::Stand : moving, vx, vy, wz);
  estimation::ErrorStateEkf ekf(robot, ekfSettings(cfg));
  safety::SafetySupervisor supervisor(lim.effort, lim.q_min, lim.q_max, lim.v_max, safetySettings(cfg));
  controllers::ControlLoop<controllers::MpcWbcController> loop(ctl, &ekf, &supervisor, robot.model().nq, robot.model().nv, robot.kNj);

  // The link and the certifier's envelope. SIMULATION values: the URDF's limits and the software's own gain bounds. A
  // deployment needs its own, conservative ones.
  hw::DdsRobotIOSettings io_settings;
  io_settings.domain = domain;
  io_settings.writer_cpu = cpu_writer;
  if (!log_prefix.empty()) io_settings.record = static_cast<std::size_t>(1200.0 * (duration + 30.0));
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
  io_settings.interface = iface;

  // Start conditions: only the standing posture has been tested as a start (upright, still, joints near it, both soles at one
  // height, no motor fault). From a state: the base orientation from the IMU, the joints from the encoders, the height from the
  // soles on z = 0. Used by the launch gate and again just before arming.
  pinocchio::Data start_data(robot.model());
  auto startState = [&](const common::RobotObservation& o, common::RobotState& st) {
    st.valid = true;
    st.q = pinocchio::neutral(robot.model());
    st.v = Eigen::VectorXd::Zero(robot.model().nv);
    st.q.segment<4>(3) << o.imu.quat_wxyz(1), o.imu.quat_wxyz(2), o.imu.quat_wxyz(3), o.imu.quat_wxyz(0);
    st.q.tail(robot.kNj) = o.joints.q;
    pinocchio::framesForwardKinematics(robot.model(), start_data, st.q);
    const double left = start_data.oMf[robot.soleFrame(model::Side::Left)].translation().z(), right = start_data.oMf[robot.soleFrame(model::Side::Right)].translation().z();
    st.q(2) = -0.5 * (left + right);
    return std::abs(left - right);
  };
  char start_detail[200] = "";
  auto startProblem = [&](const common::RobotObservation& o, bool motor_fault) -> const char* {
    common::RobotState st;
    const double soles = startState(o, st);
    if (soles > 0.02) {
      std::snprintf(start_detail, sizeof start_detail, "the soles differ by %.0f mm in height", 1e3 * soles);
      return "not standing on both feet";
    }
    Eigen::Index worst = 0;
    const double off = (o.joints.q - q_nominal.tail(robot.kNj)).cwiseAbs().maxCoeff(&worst), moving_joint = o.joints.dq.cwiseAbs().maxCoeff();
    const double tilt = std::acos(std::clamp(1.0 - 2.0 * (st.q(3) * st.q(3) + st.q(4) * st.q(4)), -1.0, 1.0));
    std::snprintf(start_detail, sizeof start_detail, "largest joint offset %.3f rad at %s, tilt %.3f rad, fastest joint %.2f rad/s", off,
                  robot.jointNames()[static_cast<std::size_t>(worst)].c_str(), tilt, moving_joint);
    return off > kStartPosture ? "not in the standing posture" : tilt > kStartTilt ? "not upright" : moving_joint > kStartVelocity ? "joints are moving"
           : motor_fault ? "a motor reports a fault code" : nullptr;
  };

  std::optional<hw::RobotLink> robot_link;  // the permission, granted at the end of the launch gate (robot build only)
#if HC_ROBOT_NETWORK
  if (network) {
    // THE LAUNCH GATE (D-074). Nothing here can send: the command writer is created by DdsRobotIO below, only after it.
    std::signal(SIGINT, [](int) { interrupted = 1; });
    std::signal(SIGTERM, [](int) { interrupted = 1; });
    std::signal(SIGHUP, [](int) { interrupted = 1; });
    const hw::DampingSettings bounds;  // stage 2a's: state age, usable rate, settle, wait and confirmation times
    hw::OwnershipMonitor::Settings ms;
    ms.domain = domain;
    ms.interface = iface;
    ms.network = &*network;
    ms.receiver = io_settings.receiver;
    hw::OwnershipMonitor monitor(robot.jointNames(), lim.q_min, lim.q_max, ms);  // no writer of ours yet: every LowCmd message is another's
    std::mt19937 rng(static_cast<unsigned>(hw::monotonicNs()));
    const std::string code = std::to_string(1000 + rng() % 9000), id8 = deployment.id.substr(0, 8);
    g_lines = {code, id8};
    if (!dry_run) {
      std::thread reader([] {
        hw::Confirmation confirmation(g_lines);
        std::string line;
        while (std::getline(std::cin, line))
          if (confirmation.feed(line, g_asked.load())) {
            g_confirmed.store(true);
            return;
          }
      });
      reader.detach();
    }
    std::printf("# launch gate: %s; deployment %s; task %s%s; at most %.0f s%s\n",
                network->rehearsal() ? ("REHEARSAL on loopback, domain " + std::to_string(domain)).c_str() : ("THE ROBOT: interface " + iface + ", domain 0").c_str(),
                deployment.id.c_str(), walk ? "walk" : step ? "step in place" : "stand", walk ? (" vx " + std::to_string(vx) + " vy " + std::to_string(vy) + " wz " + std::to_string(wz)).c_str() : "",
                duration, dry_run ? "; DRY RUN: no writer will be created" : "");
    std::fflush(stdout);
    const std::int64_t gate_start = hw::monotonicNs();
    std::int64_t ok_since = -1, ready_ns = -1, next_tick = gate_start;
    const char* bad = "starting";
    hw::DampingInputs in;
    while (true) {
      next_tick += 2000000;
      apps::sleepUntil(next_tick);
      monitor.observe(in);
      in.now_ns = hw::monotonicNs();
      in.confirmed = g_confirmed.load();
      in.signal = interrupted != 0;
      bad = hw::ownershipNotOk(in, bounds.max_state_age_s, bounds.min_rate);
      bool from_start = false;  // the reason is one of this controller's start conditions (then start_detail has the numbers)
      if (bad == nullptr) bad = startProblem(monitor.newest(), (in.state_faults & hw::kStateMotorFault) != 0), from_start = bad != nullptr;
      const double since_start = 1e-9 * static_cast<double>(in.now_ns - gate_start);
      if (in.signal) {
        std::printf("not started: stopped by the operator (%s)\n", ready_ns < 0 ? "before READY" : "before confirmation");
        return 1;
      }
      if (ready_ns < 0) {  // waiting for every condition to hold for settle_s
        if (bad != nullptr) {
          ok_since = -1;
          if (since_start > bounds.wait_s) {
            std::printf("not started: %s%s%s%s, refusing to start\n", bad, from_start ? " (" : "", from_start ? start_detail : "", from_start ? ")" : "");
            return 1;
          }
          continue;
        }
        if (ok_since < 0) ok_since = in.now_ns;
        if (1e-9 * static_cast<double>(in.now_ns - ok_since) < bounds.settle_s) continue;
        ready_ns = in.now_ns;
        if (dry_run) {
          std::printf("\nDRY RUN, READY: stream, revision, ankle mode, nobody else on rt/lowcmd, the motion controller released, standing posture (%s).\n"
                      "No writer was created and nothing was sent.\n", start_detail);
          return 0;
        }
        g_asked = true;
        std::printf("\nREADY: stream, revision, ankle mode, nobody else on rt/lowcmd, the motion controller released, standing posture (%s).\n"
                    "The robot in its support, the support ready to take the weight, emergency stop in hand?\n"
                    "Type %s and Enter, then the deployment's id (first 8 characters: %s) and Enter, to start this controller (Ctrl-C stops).\n",
                    start_detail, code.c_str(), id8.c_str());
        std::fflush(stdout);
        continue;
      }
      if (bad != nullptr) {  // READY: everything must keep holding until the confirmation
        std::printf("not started: %s%s%s%s after READY, refusing to start\n", bad, from_start ? " (" : "", from_start ? start_detail : "", from_start ? ")" : "");
        return 1;
      }
      if (!in.confirmed) {
        if (1e-9 * static_cast<double>(in.now_ns - ready_ns) > bounds.confirm_s) {
          std::printf("not started: no confirmation within %.0f s\n", bounds.confirm_s);
          return 1;
        }
        continue;
      }
      robot_link.emplace(hw::grantRobotLink(*network, in, bounds.max_state_age_s, bounds.min_rate));  // the only one in this program
      break;
    }
    monitor.stop();
    io_settings.link = &*robot_link;
    std::printf("# confirmed: the command writer is created now\n");
    std::fflush(stdout);
  }
#endif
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
  startState(obs, init);
  if (const char* why = startProblem(obs, (io.link().faults & hw::kStateMotorFault) != 0)) {
    if (std::strcmp(why, "not standing on both feet") == 0) std::printf("%s: not standing on both feet, refusing to start\n", start_detail);
    else std::printf("%s (%s), refusing to start\n", why, start_detail);
    return 1;
  }
  ctl.initialize(init);
  // The schedule follows from the USABLE states per second (the tick advanced, all checks passed), not from the messages: the
  // physical robot sends 1052 messages per second, of which 1000 carry a new tick. Judged on half a second of the stream,
  // because the first messages can arrive in a burst; up to 5 s for a stream that settles.
  double rate = 0.0;
  hw::Pacing pacing = hw::Pacing::Refuse;
  for (int attempt = 0; attempt < 10 && pacing == hw::Pacing::Refuse && !interrupted; ++attempt) {
    const hw::StreamTiming a = io.link().timing;
    apps::sleepUntil(hw::monotonicNs() + 500000000);
    const hw::StreamTiming b = io.link().timing;
    rate = b.last_ns > a.last_ns ? 1e9 * static_cast<double>(b.used - a.used) / static_cast<double>(b.last_ns - a.last_ns) : 0.0;
    pacing = hw::choosePacing(rate);
  }
  if (pacing == hw::Pacing::Refuse) {
    std::printf("%.1f usable states per s; one per 2 ms or at least 900 per s are needed, refusing to start\n", rate);
    return 1;
  }
  const bool own_clock = pacing == hw::Pacing::OwnClock;
  std::printf("# %.1f usable states per s: ticks %s\n", rate, own_clock ? "every 2 ms of this computer's clock, on the newest state" : "follow the arrivals");
  common::MotorCommand cmd;
  cmd.resize(robot.kNj);
  const auto n_ticks = static_cast<long>(std::lround(duration / 0.002));
  const auto capacity = static_cast<std::size_t>(n_ticks) + 16;
  apps::Samples age(capacity), wake(capacity), work(capacity), wbc_time(capacity), consistency(capacity), period(capacity), mpc_wait(capacity), mpc_solve(capacity),
      mpc_total(capacity), mpc_pickup(capacity);
  long overruns = 0, ticks = 0, dead_ticks = 0;
  std::uint64_t seen_request = 0;
  struct MpcRow {
    controllers::MpcWbcStatus::RequestTiming timing;
    int arrival = 0;
  };
  std::vector<MpcRow> mpc_rows;
  mpc_rows.reserve(capacity / 10 + 16);
  double t_not_armed = -1.0, t_supervisor = -1.0;
  std::vector<TickRow> rows;
  rows.reserve(capacity);
  long skipped = 0, without_state = 0, late_states = 0, overwritten = 0;
  Eigen::VectorXd tau(robot.kNj), tau_before(robot.kNj);
  struct Peaks {  // --envelope: what nominal operation asks of each joint, as the certifier sees it
    Eigen::VectorXd torque, step, feedforward, velocity, kp, kd, beyond;
  } peak;
  for (Eigen::VectorXd* v : {&peak.torque, &peak.step, &peak.feedforward, &peak.velocity, &peak.kp, &peak.kd}) v->setZero(robot.kNj);
  peak.beyond.setConstant(robot.kNj, -1e9);
  const Eigen::VectorXd no_limit = Eigen::VectorXd::Constant(robot.kNj, 1e9);
  bool have_before = false;
  std::signal(SIGINT, [](int) { interrupted = 1; });
  std::signal(SIGTERM, [](int) { interrupted = 1; });
  std::signal(SIGHUP, [](int) { interrupted = 1; });  // the terminal was closed
  std::signal(SIGPIPE, SIG_IGN);                      // ... or whoever read our output
  if (lock_memory) {  // unprivileged up to RLIMIT_MEMLOCK; everything of this run is allocated by now
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) throw std::runtime_error(std::string("mlockall: ") + std::strerror(errno) + " (ulimit -l?)");
    std::printf("# memory locked\n");
  }
  // A busy laptop preempts the controller for longer than the robot waits (D-070): not started at all then. The kernel's CPU
  // pressure: share of the last 10 s in which some task waited for a CPU. Measured: idle 0.3 %, half of the CPUs busy 0.1 %
  // (both fine), all CPUs busy 5 to 15 % (the robot falls).
  // Likewise memory: a laptop that swaps stalls every thread now and then (D-073: a run fell beside 11 000 page faults, another
  // never armed beside 75 000).
  const double cpu_pressure = pressure("/proc/pressure/cpu"), memory_pressure = pressure("/proc/pressure/memory");
  std::printf("# pressure over the last 10 s: CPU %.2f %%, memory %.2f %%\n", cpu_pressure, memory_pressure);
  if (cpu_pressure > kMaxCpuPressure) {
    std::printf("the laptop is busy: tasks waited for a CPU during %.1f %% of the last 10 s (at most %.1f %%); close other programs, refusing to start\n", cpu_pressure, kMaxCpuPressure);
    return 1;
  }
  if (memory_pressure > kMaxMemoryPressure) {
    std::printf("the laptop is short of memory: tasks stalled on memory during %.1f %% of the last 10 s (at most %.1f %%); close other programs, refusing to start\n", memory_pressure, kMaxMemoryPressure);
    return 1;
  }
  // Start-up either arms or ends here, loudly. Nothing is sent before the first write().
  io.requestArm();
  for (start = hw::monotonicNs(); !io.writerStatus().armed;) {
    if (interrupted || hw::monotonicNs() - start > 3000000000) {
      io.requestDisarm();
      for (const hw::Publisher& p : io.commandPublishers())
        if (!p.own) std::printf("rt/lowcmd is published by %s, participant %s\n", p.process.empty() ? "an unnamed process" : p.process.c_str(), p.participant.c_str());
      std::printf("not armed: %s\n", io.foreignPublishers() > 0 ? "another publisher on rt/lowcmd" : interrupted ? "interrupted" : "no fresh, upright state of the expected robot");
      return 1;
    }
    apps::sleepUntil(hw::monotonicNs() + 2000000);
  }
  // Estimator and schedule start together from the newest state.
  io.read(obs);
  hw::TickPacerSettings pacer_settings;
  pacer_settings.follow_arrivals = !own_clock;
  hw::TickPacer pacer(pacer_settings);
  pacer.start(obs.t_ns);
  const std::int64_t epoch = obs.t_ns + pacer.settings().period_ns;  // host time of slot 0: t = 0
  std::uint64_t used_seq = obs.seq;
  obs.t_ns -= epoch;
  ekf.reset(init.q.head<3>(), Eigen::Vector3d::Zero(), obs);
  std::int64_t previous = 0;
  while (!interrupted) {
    const std::int64_t accept = pacer.acceptFrom(), not_before = pacer.notBefore(), until = pacer.waitUntil();
    if (own_clock) apps::sleepUntil(not_before);  // the tick starts by time, on the newest state
    const bool got = io.waitForState(accept, until);
    if (stall_at >= 0.0 && 1e-9 * static_cast<double>(hw::monotonicNs() - epoch) >= stall_at) {
      apps::sleepUntil(hw::monotonicNs() + static_cast<std::int64_t>(1e6 * stall_ms));
      stall_at = -1.0;
    }
    if (!io.read(obs)) break;  // cannot happen: states were received before
    TickRow row;
    row.start_ns = hw::monotonicNs();
    row.state = io.stateInfo();
    row.new_states = obs.seq - used_seq;
    used_seq = obs.seq;
    row.tick = pacer.begin(row.start_ns, obs.t_ns, row.new_states > 0);
    const double t = row.tick.t;
    if (row.tick.k >= n_ticks || (kill_at >= 0.0 && t >= kill_at)) break;
    if (ticks > 0) period.add(1e-6 * static_cast<double>(row.start_ns - previous));
    previous = row.start_ns;
    row.wake_us = 1e-3 * static_cast<double>(row.start_ns - (got ? std::max(not_before, obs.t_ns) : until));
    skipped += row.tick.skipped;
    without_state += row.new_states == 0;
    late_states += row.new_states > 0 && !row.tick.on_time;
    if (row.new_states > 1) overwritten += static_cast<long>(row.new_states) - 1;
    wake.add(row.wake_us);
    age.add(1e-6 * static_cast<double>(row.start_ns - obs.t_ns));
    obs.t_ns -= epoch;
    row.now = 1e-9 * static_cast<double>(row.start_ns - epoch);
    consistency.add(1e3 * std::abs(t - row.now));
    if (walk_at > 0.0 && t >= walk_at) ctl.setGait(moving, vx, vy, wz), walk_at = 0.0;
    if (stop_at >= 0.0 && t >= stop_at) ctl.setGait(planning::GaitMode::Stand), stop_at = -1.0;
    const wbc::WbcOutput& out = loop.tick(t, row.now, obs, nullptr, cmd);
    if (inject_at >= 0.0 && t >= inject_at) {  // after the supervisor: only the certifier stands between this and the robot
      const Eigen::Index knee = 3;
      if (inject == "nan") cmd.tau_ff(knee) = std::nan("");
      else if (inject == "torque") cmd.tau_ff(knee) = 2.0 * lim.effort(knee);
      else if (inject == "gain") cmd.kp(knee) = 5000.0;
      else if (inject == "position") cmd.q_des(knee) = 10.0, cmd.kp(knee) = 1.0;
      else throw std::runtime_error("--inject expects nan, torque, gain or position");
      inject_at = -1.0;
    }
    io.write(cmd);
    row.done_ns = hw::monotonicNs();
    row.work_us = 1e-3 * static_cast<double>(row.done_ns - row.start_ns);
    row.wbc_us = out.total_us;
    row.command = io.lastCommand();
    work.add(row.work_us);
    wbc_time.add(row.wbc_us);
    if (row.done_ns > row.start_ns + 2000000) ++overruns;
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
    const auto& s = ctl.status();
    const bool armed = io.writerStatus().armed;
    if (s.last_request.seq != seen_request) {  // an MPC result was collected in this tick
      seen_request = s.last_request.seq;
      const auto& q = s.last_request;
      mpc_wait.add(1e-6 * static_cast<double>(q.worker_start_ns - q.request_ns));
      mpc_solve.add(1e-6 * static_cast<double>(q.solve_done_ns - q.worker_start_ns));
      mpc_total.add(1e-6 * static_cast<double>(q.output_published_ns - q.request_ns));
      mpc_pickup.add(1e-6 * static_cast<double>(q.received_ns - q.output_published_ns));
      if (mpc_rows.size() < mpc_rows.capacity()) mpc_rows.push_back({q, static_cast<int>(s.last_arrival)});
    }
    if (!log_prefix.empty() && rows.size() < rows.capacity()) {
      const auto& q = loop.state().q;
      row.tilt = std::acos(std::clamp(1.0 - 2.0 * (q(3) * q(3) + q(4) * q(4)), -1.0, 1.0));
      row.height = q(2);
      row.torque_ratio = (tau.array() / lim.effort.array()).abs().maxCoeff();
      row.mode = static_cast<int>(supervisor.status().mode);
      row.armed = armed;
      row.wbc_ok = s.wbc_ok;
      row.supervisor_faults = supervisor.status().faults;
      row.certifier_faults = io.writerStatus().last_faults;
      row.late_policies = s.policies_late;
      row.rejected_policies = s.policies_rejected;
      row.thread = hw::threadCounters();
      rows.push_back(row);
    }
    if (t_supervisor < 0.0 && supervisor.status().mode >= safety::Mode::Fallback) t_supervisor = t;
    if (!armed && t_not_armed < 0.0) t_not_armed = t;
    if (!armed && ++dead_ticks > 500) break;  // 1 s of damping: over
    const std::int64_t sent = io.writerStatus().last_sent_ns;
    if (ticks > 50 && row.done_ns - sent > 50000000) {  // the writer hangs: nothing reaches the robot any more, say so and end
      std::printf("the writer thread has not sent anything for %.0f ms\n", 1e-6 * static_cast<double>(row.done_ns - sent));
      break;
    }
  }
  if (kill_at >= 0.0) {
    std::printf("# control thread stopped at %.3f s\n", kill_at);
    apps::sleepUntil(hw::monotonicNs() + 1000000000);  // the writer is on its own
  }
  const hw::LinkStatus link = io.link();
  io.stop();  // damping is the last word; the logs are ours now
  const hw::WriterStatus w = io.writerStatus();
  if (!log_prefix.empty()) {
    auto open = [&](const char* suffix, const char* header) {
      std::FILE* f = std::fopen((log_prefix + suffix).c_str(), "w");
      if (!f) throw std::runtime_error("cannot write " + log_prefix + suffix);
      std::fprintf(f, "%s\n", header);
      return f;
    };
    auto ns = [](std::int64_t x) { return static_cast<long long>(x); };
    std::FILE* f = open(".ticks.csv", "k,t,now,skipped,on_time,behind_ms,start_ns,done_ns,wake_us,work_us,wbc_us,seq,new_states,robot_tick,receive_ns,sent_ns,command,tilt,height,"
                                      "torque_ratio,mode,armed,wbc_ok,supervisor_faults,certifier_faults,late,rejected,majflt,minflt,nivcsw");
    for (const TickRow& x : rows) {
      std::int64_t sent = 0;
      apps::readStamp(x.state.reserve, sent);
      std::fprintf(f, "%ld,%.6f,%.6f,%ld,%d,%.3f,%lld,%lld,%.1f,%.1f,%.1f,%llu,%llu,%u,%lld,%lld,%llu,%.4f,%.4f,%.3f,%d,%d,%d,0x%x,0x%x,%ld,%ld,%ld,%ld,%ld\n", x.tick.k, x.tick.t, x.now,
                   x.tick.skipped, x.tick.on_time, x.tick.behind_ms, ns(x.start_ns), ns(x.done_ns), x.wake_us, x.work_us, x.wbc_us,
                   static_cast<unsigned long long>(x.state.seq), static_cast<unsigned long long>(x.new_states), x.state.tick, ns(x.state.receive_ns), ns(sent),
                   static_cast<unsigned long long>(x.command), x.tilt, x.height, x.torque_ratio, x.mode, x.armed, x.wbc_ok, x.supervisor_faults, x.certifier_faults, x.late_policies,
                   x.rejected_policies, x.thread.major_faults, x.thread.minor_faults, x.thread.involuntary_switches);
    }
    std::fclose(f);
    f = open(".mpc.csv", "seq,arrival,request_ns,request_published_ns,worker_start_ns,solve_done_ns,output_published_ns,received_ns,cpu_start,cpu_end");
    for (const MpcRow& x : mpc_rows)
      std::fprintf(f, "%llu,%d,%lld,%lld,%lld,%lld,%lld,%lld,%d,%d\n", static_cast<unsigned long long>(x.timing.seq), x.arrival, ns(x.timing.request_ns), ns(x.timing.request_published_ns),
                   ns(x.timing.worker_start_ns), ns(x.timing.solve_done_ns), ns(x.timing.output_published_ns), ns(x.timing.received_ns), x.timing.cpu_start, x.timing.cpu_end);
    std::fclose(f);
    f = open(".states.csv", "receive_ns,sent_ns,robot_tick,seq,faults,majflt,minflt,nivcsw");
    for (const hw::StateRecord& x : io.stateLog()) {
      std::int64_t sent = 0;
      apps::readStamp(x.reserve, sent);
      std::fprintf(f, "%lld,%lld,%u,%llu,0x%x,%ld,%ld,%ld\n", ns(x.receive_ns), ns(sent), x.tick, static_cast<unsigned long long>(x.seq), x.faults, x.thread.major_faults,
                   x.thread.minor_faults, x.thread.involuntary_switches);
    }
    std::fclose(f);
    f = open(".wire.csv", "command,stamp_ns,taken_ns,certified_ns,sent_ns,faults,damping,slot,torque_slot,torque_ratio,step_slot,step_ratio,majflt,minflt,nivcsw");
    for (const hw::WireRecord& x : io.wireLog())
      std::fprintf(f, "%llu,%lld,%lld,%lld,%lld,0x%x,%d,%d,%d,%.4f,%d,%.4f,%ld,%ld,%ld\n", static_cast<unsigned long long>(x.seq), ns(x.stamp_ns), ns(x.taken_ns), ns(x.certified_ns), ns(x.sent_ns), x.faults,
                   x.damping, x.slot, x.torque_slot, x.torque_ratio, x.step_slot, x.step_ratio, x.thread.major_faults, x.thread.minor_faults, x.thread.involuntary_switches);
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
  const auto& s = ctl.status();
  std::printf("control result: %ld ticks | base at x %.3f y %.3f z %.3f m (estimate) | steps %d | commands certified %ld, damped %ld", ticks, loop.state().q(0),
              loop.state().q(1), loop.state().q(2), s.steps, w.certified, w.damped);
  if (t_not_armed >= 0.0) std::printf(" | certifier disarmed at %.3f s", t_not_armed);
  std::printf(" (%s)\n", hw::describeCommandFaults(w.latched_faults).c_str());
  printSafety(supervisor);
  if (t_supervisor >= 0.0) std::printf("supervisor left nominal operation at %.3f s\n", t_supervisor);
  std::printf("mpc: policies on time %ld, late %ld, expired %ld, rejected %ld | WBC failures %ld\n", s.policies_on_time, s.policies_late, s.policies_expired, s.policies_rejected,
              s.wbc_failures);
  std::printf("control periods: %ld ticks, skipped %ld (%.3f %%), longer than 2 ms %ld | states: lost on the way %ld, rejected %ld, overwritten before use %ld, ticks on an old state %ld, "
              "on a late one %ld\n", ticks, skipped, 100.0 * static_cast<double>(skipped) / std::max(1.0, static_cast<double>(ticks + skipped)), overruns, link.timing.skipped_ticks,
              link.timing.rejected, overwritten, without_state, late_states);
  std::printf("link: %ld states received, longest gap %.2f ms\n", link.timing.received, link.timing.max_interval_ms);
  period.print("time between ticks", "ms");
  consistency.print("|controller time - host time|", "ms");
  age.print("age of the state at its tick", "ms");
  wake.print("wake-up delay of the control thread", "us");
  work.print("control tick, read to write", "us");
  wbc_time.print("WBC", "us");
  mpc_total.print("MPC, request to publication", "ms");
  mpc_wait.print("  of it waiting for the worker", "ms");
  mpc_solve.print("  of it computing", "ms");
  mpc_pickup.print("MPC, publication to use by the control thread", "ms");
  std::printf("write() to the return of the DDS write: longest %.0f us | writes refused by DDS %ld\n", 1e-3 * static_cast<double>(w.max_write_to_wire_ns), w.write_failures);
  return t_not_armed >= 0.0 ? 3 : 0;
} catch (const std::exception& e) {
  std::fprintf(stderr, "%s: %s\n", argv[0], e.what());
  return 1;
}
