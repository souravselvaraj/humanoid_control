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
//   SUPPORTED START (D-075; stand only): ... --supported-start --posture-config posture.conf
//     The robot hangs in its support, feet free. The gate checks the posture stage's start conditions instead of the standing
//     posture. After the confirmation the posture stage (humanoid_hw/posture.hpp) brings the joints to the standing posture
//     through this program's one writer; the operator lowers the support until the feet stand and types GROUND: the controller
//     and its EKF are initialized from the measured state and computed in the shadow (not sent); when READY FOR HANDOVER is shown
//     (every readiness condition held for 2 s: humanoid_hw/handover.hpp), the operator types HANDOVER and the commands pass from
//     the posture stage to the controller in 1 s, exactly torque-blended. Then the controller stands. Any fault of the posture
//     stage: damping, then the end; a controller fault during the blend: back to the posture stage.
//     On loopback without --rehearsal (tests): --ground-at T and --handover-when-ready take the operator's two steps.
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
#include "humanoid_hw/handover.hpp"
#include "humanoid_hw/launch_gate.hpp"
#include "humanoid_hw/posture.hpp"
#include "humanoid_hw/ownership_monitor.hpp"
#include "humanoid_hw/tick_pacer.hpp"
#include "humanoid_model/robot_model.hpp"
#include "safety_app.hpp"
#include "start_conditions.hpp"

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
#include <chrono>
#include <exception>
#include <fstream>
#include <sstream>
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
  int mode = 0, armed = 0, wbc_ok = 0, handover = -1;  // handover: HandoverPhase (supported start), -1 otherwise
  double w = 0.0;                                      // the controller's share of the command sent (supported start)
  unsigned supervisor_faults = 0, certifier_faults = 0;
  long late_policies = 0, rejected_policies = 0;
  hw::ThreadCounters thread;
};
// Start conditions: apps/start_conditions.hpp (what the acceptance runs start from, with room for their sensor noise and biases).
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
// The supported start's two later steps (typed after the confirmation; the same reader thread).
std::atomic<bool> g_ask_ground{false}, g_ground{false}, g_ask_handover{false}, g_handover{false};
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
  bool supported = false, handover_when_ready = false;
  std::string posture_config;
  double ground_at = -1.0, fail_controller_at = -1.0;
  std::string on_conflict = "damping";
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
    else if (a == "--supported-start") supported = true;
    else if (a == "--posture-config") posture_config = next();
    else if (a == "--ground-at") ground_at = std::stod(next());          // loopback tests only: GROUND at this time
    else if (a == "--handover-when-ready") handover_when_ready = true;    // loopback tests only: HANDOVER once READY
    else if (a == "--on-conflict") on_conflict = next();  // D-075 evaluation on loopback: damping (as accepted) | silence
    else if (a == "--fail-controller-at") fail_controller_at = std::stod(next()), faults_given = true;  // tests: the controller reported failed for 0.1 s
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
  if (supported && posture_config.empty()) throw std::runtime_error("--supported-start needs --posture-config FILE");
  if (on_conflict != "damping" && on_conflict != "silence") throw std::runtime_error("--on-conflict damping|silence");
  if (on_conflict != "damping" && (hardware || rehearsal)) throw std::runtime_error("--on-conflict silence is an evaluation on loopback, not decided for the robot");
  if (!supported && (!posture_config.empty() || ground_at >= 0.0 || handover_when_ready)) throw std::runtime_error("--posture-config, --ground-at, --handover-when-ready only with --supported-start");
  if (supported && (walk || step || walk_at > 0.0 || stop_at >= 0.0)) throw std::runtime_error("--supported-start: the controller stands only (no --vx, --vy, --wz, --step, --walk-at, --stop-at)");
  if (supported && (hardware || rehearsal) && (ground_at >= 0.0 || handover_when_ready)) throw std::runtime_error("--ground-at and --handover-when-ready are for loopback tests: the operator types GROUND and HANDOVER");
  {
    hw::ControllerRequest request;
    request.hardware = hardware || rehearsal;
    request.robot = hardware;
    request.deployment = deployed;
    request.configured = configured;
    request.fault_injection = faults_given;
    request.domain_given = domain_given;
    request.mpc_cpus = !mpc_cpus.empty();
    request.supported = supported;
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
  io_settings.conflict_silence = on_conflict == "silence";

  // Start conditions (apps/start_conditions.hpp): used by the launch gate and again just before arming.
  apps::StartConditions start_conditions(robot, q_nominal);
  const char* start_detail = start_conditions.detail();
  auto startState = [&](const common::RobotObservation& o, common::RobotState& st) { return start_conditions.startState(o, st); };
  auto startProblem = [&](const common::RobotObservation& o, bool motor_fault) { return start_conditions.problem(o, motor_fault); };

  // Supported start (D-075): the posture stage's settings and start conditions (joints still, within range, within its reach).
  hw::PostureSettings posture_settings;
  if (supported) {
    posture_settings = hw::loadPostureSettings(posture_config, robot.jointNames(), q_nominal.tail(robot.kNj));
    posture_settings.hold_s = duration + 10.0;  // ended by the handover, or by the end of the run
    std::ifstream f(posture_config, std::ios::binary);
    std::stringstream bytes;
    bytes << f.rdbuf();
    std::printf("# supported start: posture configuration %s, sha256 %s\n", posture_config.c_str(), hw::sha256(bytes.str()).c_str());
  }
  char supported_detail[200] = "";
  auto supportedProblem = [&](const common::RobotObservation& o, bool motor_fault) -> const char* {
    Eigen::Index worst = 0;
    const double fastest = o.joints.dq.cwiseAbs().maxCoeff();
    const double beyond = std::max((o.joints.q - lim.q_max).maxCoeff(), (lim.q_min - o.joints.q).maxCoeff());
    const double travel = (q_nominal.tail(robot.kNj) - o.joints.q).cwiseAbs().maxCoeff(&worst);
    std::snprintf(supported_detail, sizeof supported_detail, "fastest joint %.2f rad/s, furthest from the standing posture %.3f rad at %s", fastest, travel,
                  robot.jointNames()[static_cast<std::size_t>(worst)].c_str());
    return fastest > apps::kStartVelocity ? "joints are moving" : beyond > 0.05 ? "a joint is outside its range" : travel > posture_settings.max_travel ? "a joint is too far from the standing posture"
           : motor_fault ? "a motor reports a fault code" : nullptr;
  };
  auto gateProblem = [&](const common::RobotObservation& o, bool motor_fault) { return supported ? supportedProblem(o, motor_fault) : startProblem(o, motor_fault); };
  const char* gate_detail = supported ? supported_detail : start_detail;
  const char* gate_name = supported ? "the posture stage's start conditions" : "standing posture";
  std::optional<hw::RobotLink> robot_link;  // the permission, granted at the end of the launch gate (robot build only)
  // The gate's observations stay until the end (D-075 review): checked again just before arming, and the robot's motion
  // controller asked during the whole run.
  std::unique_ptr<hw::OwnershipMonitor> gate_monitor;
  const hw::DampingSettings gate_bounds;  // stage 2a's: state age, usable rate, settle, wait and confirmation times
#if HC_ROBOT_NETWORK
  if (network) {
    // THE LAUNCH GATE (D-074). Nothing here can send: the command writer is created by DdsRobotIO below, only after it.
    std::signal(SIGINT, [](int) { interrupted = 1; });
    std::signal(SIGTERM, [](int) { interrupted = 1; });
    std::signal(SIGHUP, [](int) { interrupted = 1; });
    const hw::DampingSettings& bounds = gate_bounds;
    hw::OwnershipMonitor::Settings ms;
    ms.domain = domain;
    ms.interface = iface;
    ms.network = &*network;
    ms.receiver = io_settings.receiver;
    gate_monitor = std::make_unique<hw::OwnershipMonitor>(robot.jointNames(), lim.q_min, lim.q_max, ms);  // no writer of ours yet: every LowCmd message is another's
    hw::OwnershipMonitor& monitor = *gate_monitor;
    std::mt19937 rng(static_cast<unsigned>(hw::monotonicNs()));
    const std::string code = std::to_string(1000 + rng() % 9000), id8 = deployment.id.substr(0, 8);
    g_lines = {code, id8};
    if (!dry_run) {
      std::thread reader([] {
        hw::Confirmation confirmation(g_lines);
        std::string line;
        while (std::getline(std::cin, line)) {
          if (!g_confirmed.load()) {
            if (confirmation.feed(line, g_asked.load())) g_confirmed.store(true);
            continue;
          }
          // The supported start's later steps: each word only once it has been asked for (nothing typed ahead counts).
          while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
          if (line == "GROUND" && g_ask_ground.load()) g_ground.store(true);
          if (line == "HANDOVER" && g_ask_handover.load()) g_handover.store(true);
        }
      });
      reader.detach();
    }
    std::printf("# launch gate: %s; deployment %s; task %s%s; at most %.0f s%s\n",
                network->rehearsal() ? ("REHEARSAL on loopback, domain " + std::to_string(domain)).c_str() : ("THE ROBOT: interface " + iface + ", domain 0").c_str(),
                deployment.id.c_str(), supported ? "SUPPORTED START: posture stage, then stand" : walk ? "walk" : step ? "step in place" : "stand", walk ? (" vx " + std::to_string(vx) + " vy " + std::to_string(vy) + " wz " + std::to_string(wz)).c_str() : "",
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
      if (bad == nullptr) bad = gateProblem(monitor.newest(), (in.state_faults & hw::kStateMotorFault) != 0), from_start = bad != nullptr;
      const double since_start = 1e-9 * static_cast<double>(in.now_ns - gate_start);
      if (in.signal) {
        std::printf("not started: stopped by the operator (%s)\n", ready_ns < 0 ? "before READY" : "before confirmation");
        return 1;
      }
      if (ready_ns < 0) {  // waiting for every condition to hold for settle_s
        if (bad != nullptr) {
          ok_since = -1;
          if (since_start > bounds.wait_s) {
            std::printf("not started: %s%s%s%s, refusing to start\n", bad, from_start ? " (" : "", from_start ? gate_detail : "", from_start ? ")" : "");
            return 1;
          }
          continue;
        }
        if (ok_since < 0) ok_since = in.now_ns;
        if (1e-9 * static_cast<double>(in.now_ns - ok_since) < bounds.settle_s) continue;
        ready_ns = in.now_ns;
        if (dry_run) {
          std::printf("\nDRY RUN, READY: stream, revision, ankle mode, nobody else on rt/lowcmd, the motion controller released, %s (%s).\n"
                      "No writer was created and nothing was sent.\n", gate_name, gate_detail);
          return 0;
        }
        g_asked = true;
        std::printf("\nREADY: stream, revision, ankle mode, nobody else on rt/lowcmd, the motion controller released, %s (%s).\n"
                    "The robot in its support, the support ready to take the weight, emergency stop in hand?\n"
                    "Type %s and Enter, then the deployment's id (first 8 characters: %s) and Enter, to start %s (Ctrl-C stops).\n",
                    gate_name, gate_detail, code.c_str(), id8.c_str(), supported ? "the POSTURE STAGE (the controller follows only after GROUND and HANDOVER)" : "this controller");
        std::fflush(stdout);
        continue;
      }
      if (bad != nullptr) {  // READY: everything must keep holding until the confirmation
        std::printf("not started: %s%s%s%s after READY, refusing to start\n", bad, from_start ? " (" : "", from_start ? gate_detail : "", from_start ? ")" : "");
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
  if (supported) {  // the posture stage starts from here; the controller only at GROUND
    if (const char* why = supportedProblem(obs, (io.link().faults & hw::kStateMotorFault) != 0)) {
      std::printf("%s (%s), refusing to start\n", why, supported_detail);
      return 1;
    }
  } else {
    if (const char* why = startProblem(obs, (io.link().faults & hw::kStateMotorFault) != 0)) {
      if (std::strcmp(why, "not standing on both feet") == 0) std::printf("%s: not standing on both feet, refusing to start\n", start_detail);
      else std::printf("%s (%s), refusing to start\n", why, start_detail);
      return 1;
    }
    ctl.initialize(init);
  }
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
  // The gate's conditions once more, just before arming (D-075 review: they were up to about 30 s old by now). Our writer exists
  // but has sent nothing, so every LowCmd message still is another's; the start conditions on the newest state.
  if (gate_monitor) {
    hw::DampingInputs in;
    gate_monitor->observe(in);
    in.now_ns = hw::monotonicNs();
    const char* bad = hw::ownershipNotOk(in, gate_bounds.max_state_age_s, gate_bounds.min_rate);
    io.read(obs);
    const bool motor_fault = (io.link().faults & hw::kStateMotorFault) != 0;
    if (bad == nullptr) bad = supported ? supportedProblem(obs, motor_fault) : startProblem(obs, motor_fault);
    if (bad != nullptr) {
      std::printf("not armed: %s (checked again just before arming)\n", bad);
      return 1;
    }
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
  if (!supported) ekf.reset(init.q.head<3>(), Eigen::Vector3d::Zero(), obs);
  // Supported start (D-075): the posture stage from the measured posture; the controller is initialized at GROUND on a helper
  // thread (it allocates), during which this thread does not touch it; its time and the EKF's start at GROUND.
  std::unique_ptr<hw::PostureSession> posture;
  hw::HandoverSession handover;
  if (supported) posture = std::make_unique<hw::PostureSession>(posture_settings, obs.joints.q);
  apps::FootLoadEstimate feet(robot, q_nominal);  // the feet's share of the weight, from the knees' torques (readiness and display)
  apps::EstimatorReadiness estimator_ready;
  std::atomic<double> feet_share{0.0};
  // Once a second for the operator, until the blend: the joint furthest from the standing posture (settled needs every joint within
  // settled_error, else POSTURE HELD never comes) and, after GROUND, the readiness condition that is missing.
  std::atomic<double> posture_error{0.0};
  std::atomic<int> posture_joint{0};
  std::atomic<const char*> waiting_for{""};
  // Nothing in the control loop allocates, blocks or prints for the supported start: the controller is initialized by a thread
  // made here that waits for GROUND; the operator's messages are printed by another one that watches `announce`.
  std::atomic<bool> init_request{false}, init_done{false}, init_quit{false};
  bool controller_running = false, asked_ground = false;
  double t_ground = 0.0;
  std::int64_t t_ground_ns = 0;
  common::RobotState ground_state;
  ground_state.q.setZero(robot.model().nq);
  ground_state.v.setZero(robot.model().nv);
  common::RobotObservation obs_c;  // the observation on the controller's clock (from GROUND)
  obs_c.joints.resize(robot.kNj);
  common::MotorCommand cmd_posture, cmd_out;
  cmd_posture.resize(robot.kNj);
  cmd_out.resize(robot.kNj);
  wbc::WbcOutput idle;
  std::thread init_thread, announcer;
  std::atomic<bool> init_failed{false};
  std::atomic<double> remaining_s{1e9};  // until the run's end (the announcer warns at 30, 15, 5 s)
  // Whatever ends this scope, also an exception, joins both threads before DdsRobotIO (declared earlier) is destroyed, so that its
  // last damping is sent: a joinable std::thread at an exception would end the program at once (D-075 review).
  struct Joiner {
    std::atomic<bool>& a;
    std::atomic<bool>& b;
    std::thread& x;
    std::thread& y;
    ~Joiner() {
      a = true, b = true;
      if (x.joinable()) x.join();
      if (y.joinable()) y.join();
    }
  };
  // announce: 0 nothing new; 1 posture held; 2 GROUND accepted; 3..: 10 + HandoverPhase; the reason a static string.
  std::atomic<int> announce{0};
  std::atomic<const char*> announce_reason{""};
  std::atomic<bool> announcer_quit{false};
  Joiner joiner{init_quit, announcer_quit, init_thread, announcer};
  if (supported) {
    init_thread = std::thread([&] {
      while (!init_request.load() && !init_quit.load()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
      if (init_quit.load()) return;
      try {
        ctl.initialize(ground_state);  // allocates (WBC prewarm): off the control thread, which does not touch ctl meanwhile
        init_done.store(true);
      } catch (const std::exception&) {
        init_failed.store(true);  // the controller never runs: no READY; the operator ends the run
        announce.store(3);
      }
    });
    announcer = std::thread([&] {
      int last = 0, warned = 1000;
      std::int64_t next_share = 0;
      const std::int64_t show_from = hw::monotonicNs() + 5000000000LL;  // the ramp and the start of the move first
      while (!announcer_quit.load()) {
        // The run's end is damping in every phase: announced, so that the support carries the robot by then (D-075 review).
        const double left = remaining_s.load();
        for (const int w : {30, 15, 5})
          if (left <= w && warned > w) {
            warned = w;
            std::printf("THE RUN ENDS IN %d s WITH DAMPING: take the robot's weight with the support now (Ctrl-C ends it at once).\n", w);
            std::fflush(stdout);
          }
        // Until POSTURE HELD (after the ramp's 5 s): how far the furthest joint still is. While the support is being lowered (after
        // POSTURE HELD, before the blend): the feet's estimated share and, after GROUND, what readiness still lacks; once a second.
        const bool lowering = last == 1 || last == 2 || last == 10 + static_cast<int>(hw::HandoverPhase::Shadow);
        if ((last == 0 || lowering) && hw::monotonicNs() >= next_share && hw::monotonicNs() >= show_from) {
          if (lowering)
            std::printf("  the feet carry about %.0f %% of the weight (estimated from the knees; the handover needs 50 to 90 %%)", 100.0 * feet_share.load());
          else
            std::printf("  posture:");
          std::printf(" | furthest joint %s %.3f rad from the posture (needs %.2f)", robot.jointNames()[static_cast<std::size_t>(posture_joint.load())].c_str(),
                      posture_error.load(), posture_settings.settled_error);
          if (last == 2 || last == 10 + static_cast<int>(hw::HandoverPhase::Shadow)) std::printf(" | not ready: %s", waiting_for.load());
          std::printf("\n");
          std::fflush(stdout);
          next_share = hw::monotonicNs() + 1000000000;
        }
        const int a = announce.exchange(0);
        if (a != 0 && a != last) {
          last = a;
          const char* why = announce_reason.load();
          if (a == 1) std::printf("POSTURE HELD. Lower the support until both feet stand on the floor, then type GROUND and Enter.\n");
          else if (a == 2) std::printf("GROUND: the controller is initialized from the measured state and computed in the shadow (not sent)\n");
          else if (a == 3) std::printf("THE CONTROLLER COULD NOT BE INITIALIZED: no handover is possible. Take the weight with the support, then Ctrl-C.\n");
          else if (a == 10 + static_cast<int>(hw::HandoverPhase::Ready)) std::printf("READY FOR HANDOVER: posture settled, standing posture, estimator and controller ready for 2 s. Type HANDOVER and Enter.\n");
          else if (a == 10 + static_cast<int>(hw::HandoverPhase::Shadow)) std::printf("not ready any more: %s\n", why);
          else if (a == 10 + static_cast<int>(hw::HandoverPhase::Blend)) std::printf("HANDOVER: the commands pass to the controller in 1 s\n");
          else if (a == 10 + static_cast<int>(hw::HandoverPhase::Reverting)) std::printf("REVERTING to the posture stage: %s\n", why);
          else if (a == 10 + static_cast<int>(hw::HandoverPhase::Controller)) std::printf("CONTROLLER: standing\n");
          else if (a == 10 + static_cast<int>(hw::HandoverPhase::Damping)) std::printf("DAMPING: the posture stage: %s\n", why);
          std::fflush(stdout);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    });
  }
  hw::HandoverPhase shown_phase = hw::HandoverPhase::Posture;
  if (supported) std::printf("POSTURE STAGE: the joints go to the standing posture (about %.0f s)\n", posture_settings.ramp_s + hw::PostureReference(obs.joints.q, posture_settings.target, posture_settings.v_ref_max, posture_settings.a_ref_max).duration());
  std::fflush(stdout);
  std::int64_t previous = 0;
  hw::DampingInputs run_in;
  int mode_unknown_ticks = 0;
  const char* mode_lost = nullptr;
  bool writer_hung = false;
  while (!interrupted) {
    const std::int64_t accept = pacer.acceptFrom(), not_before = pacer.notBefore(), until = pacer.waitUntil();
    if (own_clock) apps::sleepUntil(not_before);  // the tick starts by time, on the newest state
    const bool got = io.waitForState(accept, until);
    if (stall_at >= 0.0 && 1e-9 * static_cast<double>(hw::monotonicNs() - epoch) >= stall_at) {
      apps::sleepUntil(hw::monotonicNs() + static_cast<std::int64_t>(1e6 * stall_ms));
      stall_at = -1.0;
    }
    if (!io.read(obs)) break;  // cannot happen: states were received before
    if (gate_monitor) {  // the robot's motion controller, asked every 0.5 s during the whole run (the traffic is ours now: not judged)
      gate_monitor->observe(run_in);
      mode_unknown_ticks = run_in.mode_released < 0 ? mode_unknown_ticks + 1 : 0;
      if (run_in.mode_released == 0) mode_lost = "the robot's motion controller reports itself active";
      else if (mode_unknown_ticks > 1500) mode_lost = "the robot's motion controller has not answered for 3 s";
      if (mode_lost != nullptr) break;
    }
    TickRow row;
    row.start_ns = hw::monotonicNs();
    row.state = io.stateInfo();
    row.new_states = obs.seq - used_seq;
    used_seq = obs.seq;
    row.tick = pacer.begin(row.start_ns, obs.t_ns, row.new_states > 0);
    const double t = row.tick.t;
    if (row.tick.k >= n_ticks || (kill_at >= 0.0 && t >= kill_at)) break;
    remaining_s.store(0.002 * static_cast<double>(n_ticks - row.tick.k));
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
    const wbc::WbcOutput* outp = &idle;
    const common::MotorCommand* send = &cmd;
    if (!supported) {
      outp = &loop.tick(t, row.now, obs, nullptr, cmd);
    } else {
      const double age = 1e-9 * static_cast<double>(row.start_ns - row.state.receive_ns);
      const bool motor_fault = (io.link().faults & hw::kStateMotorFault) != 0;
      posture->tick(t, true, age, motor_fault, obs.joints, cmd_posture);
      feet_share.store(feet.update(cmd_posture, obs.joints, 0.002));
      {  // the operator's display (no allocation: a reduction over an expression)
        Eigen::Index worst = 0;
        posture_error.store((posture_settings.target - obs.joints.q).cwiseAbs().maxCoeff(&worst));
        posture_joint.store(static_cast<int>(worst));
      }
      obs_c = obs;  // same sizes: no allocation
      obs_c.t_ns -= t_ground_ns;
      if (init_done.load() && !controller_running) {  // the helper thread has finished: the controller is this thread's again
        ekf.reset(ground_state.q.head<3>(), Eigen::Vector3d::Zero(), obs_c);
        controller_running = true;
      }
      hw::HandoverInputs in;
      if (controller_running) {  // the shadow (and later the controller itself), on its own clock from GROUND
        const bool fail = fail_controller_at >= 0.0 && t >= fail_controller_at && t < fail_controller_at + 0.1;
        outp = &loop.tick(t - t_ground, row.now - t_ground, obs_c, nullptr, cmd, fail);
        const auto& st = loop.state();
        in.estimator_ok = estimator_ready.update(st.q, st.v, obs.imu.quat_wxyz, 0.002);
        in.controller_ok = ctl.status().wbc_ok && ctl.status().policy_ok && std::strcmp(ctl.status().phase, "mpc") == 0 && supervisor.status().mode == safety::Mode::Nominal;
      }
      in.posture_settled = posture->settled();
      in.posture_fault = posture->aborted() || (posture->phase() == hw::PosturePhase::Ended && handover.phase() != hw::HandoverPhase::Controller);
      in.posture_ended = posture->phase() == hw::PosturePhase::Ended;
      in.start_ok = startProblem(obs, motor_fault) == nullptr;
      in.feet_loaded = feet_share.load() >= 0.5 && feet_share.load() <= 0.9;
      in.ground = g_ground.exchange(false) || (ground_at >= 0.0 && t >= ground_at);  // typed: taken now or dropped (never kept)
      in.handover = g_handover.exchange(false) || (handover_when_ready && handover.ready());
      const hw::HandoverPhase before = handover.phase();
      row.w = handover.tick(t, in);
      waiting_for.store(handover.reason());
      if (handover.initializeNow()) {  // GROUND accepted: the controller and the EKF from the measured state now
        g_ask_ground = false;
        t_ground = t;
        t_ground_ns = static_cast<std::int64_t>(std::llround(t * 1e9));
        startState(obs, ground_state);  // sized before the loop: no allocation
        init_request.store(true);
        announce.store(2);
      }
      if (posture->settled() && handover.phase() == hw::HandoverPhase::Posture && !asked_ground) {
        asked_ground = true;
        g_ask_ground = true;
        announce.store(1);
      }
      const hw::HandoverPhase now_phase = handover.phase();
      if (now_phase != shown_phase) {
        g_ask_handover = now_phase == hw::HandoverPhase::Ready;
        if (now_phase == hw::HandoverPhase::Controller) posture->end("handed over to the controller");
        announce_reason.store(now_phase == hw::HandoverPhase::Damping ? posture->reason() : handover.reason());
        if (!(now_phase == hw::HandoverPhase::Shadow && shown_phase != hw::HandoverPhase::Ready)) announce.store(10 + static_cast<int>(now_phase));
        shown_phase = now_phase;
      }
      (void)before;
      if (now_phase == hw::HandoverPhase::Controller) send = &cmd;
      else if (now_phase == hw::HandoverPhase::Blend || now_phase == hw::HandoverPhase::Reverting) common::blendCommands(cmd_posture, cmd, row.w, cmd_out), send = &cmd_out;
      else send = &cmd_posture;  // the posture stage's (its damping after a fault)
      row.handover = static_cast<int>(now_phase);
      if (now_phase == hw::HandoverPhase::Ended) break;
    }
    const wbc::WbcOutput& out = *outp;
    if (inject_at >= 0.0 && t >= inject_at) {  // after the supervisor: only the certifier stands between this and the robot
      const Eigen::Index knee = 3;
      if (inject == "nan") cmd.tau_ff(knee) = std::nan("");
      else if (inject == "torque") cmd.tau_ff(knee) = 2.0 * lim.effort(knee);
      else if (inject == "gain") cmd.kp(knee) = 5000.0;
      else if (inject == "position") cmd.q_des(knee) = 10.0, cmd.kp(knee) = 1.0;
      else throw std::runtime_error("--inject expects nan, torque, gain or position");
      inject_at = -1.0;
    }
    io.write(*send);
    row.done_ns = hw::monotonicNs();
    row.work_us = 1e-3 * static_cast<double>(row.done_ns - row.start_ns);
    row.wbc_us = out.total_us;
    row.command = io.lastCommand();
    work.add(row.work_us);
    wbc_time.add(row.wbc_us);
    if (row.done_ns > row.start_ns + 2000000) ++overruns;
    ++ticks;
    common::motorTorque(*send, obs.joints.q, obs.joints.dq, no_limit, tau);
    if (io.writerStatus().armed && supervisor.status().mode <= safety::Mode::Degraded && (!supported || handover.phase() == hw::HandoverPhase::Controller)) {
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
      writer_hung = true;
      break;
    }
  }
  if (supported) {  // the writer first: damping as the last word at once (joining the helpers can take up to 20 ms)
    io.stop();
    init_quit = true;
    if (init_thread.joinable()) init_thread.join();
    announcer_quit = true;
    if (announcer.joinable()) announcer.join();
  }
  if (supported) std::printf("supported start: %s, posture %s (%s), reverts %d\n", hw::handoverName(handover.phase()), hw::postureName(posture->phase()), posture->reason(), handover.reverts());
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
                                      "torque_ratio,mode,armed,wbc_ok,supervisor_faults,certifier_faults,late,rejected,majflt,minflt,nivcsw,handover,w");
    for (const TickRow& x : rows) {
      std::int64_t sent = 0;
      apps::readStamp(x.state.reserve, sent);
      std::fprintf(f, "%ld,%.6f,%.6f,%ld,%d,%.3f,%lld,%lld,%.1f,%.1f,%.1f,%llu,%llu,%u,%lld,%lld,%llu,%.4f,%.4f,%.3f,%d,%d,%d,0x%x,0x%x,%ld,%ld,%ld,%ld,%ld,%d,%.4f\n", x.tick.k, x.tick.t, x.now,
                   x.tick.skipped, x.tick.on_time, x.tick.behind_ms, ns(x.start_ns), ns(x.done_ns), x.wake_us, x.work_us, x.wbc_us,
                   static_cast<unsigned long long>(x.state.seq), static_cast<unsigned long long>(x.new_states), x.state.tick, ns(x.state.receive_ns), ns(sent),
                   static_cast<unsigned long long>(x.command), x.tilt, x.height, x.torque_ratio, x.mode, x.armed, x.wbc_ok, x.supervisor_faults, x.certifier_faults, x.late_policies,
                   x.rejected_policies, x.thread.major_faults, x.thread.minor_faults, x.thread.involuntary_switches, x.handover, x.w);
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
  if (mode_lost != nullptr) {
    std::printf("ENDED: %s\n", mode_lost);
    return 5;
  }
  if (writer_hung) return 4;
  if (supported) {  // D-075: 130 stopped by the operator, 2 a fault of the posture stage, 3 the certifier ended it, 0 the run's end
    if (interrupted) return 130;
    if (handover.phase() == hw::HandoverPhase::Damping || handover.phase() == hw::HandoverPhase::Ended) return 2;
  }
  return t_not_armed >= 0.0 ? 3 : 0;
} catch (const std::exception& e) {
  std::fprintf(stderr, "%s: %s\n", argv[0], e.what());
  return 1;
}
