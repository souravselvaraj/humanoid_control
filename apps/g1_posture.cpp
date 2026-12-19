// g1_posture: stages 2b and 3 of commissioning (docs/HARDWARE_COMMISSIONING.md, D-075). The robot hangs in its support, feet free.
//   g1_posture --deployment DIR --config posture.conf (--posture | --joint NAME --test pulse|step) [--log PREFIX] [--dry-run]
//              [--domain 77]                                              the simulated robot, loopback
//   ROBOT BUILD ONLY (HC_ROBOT_NETWORK, preset robot; humanoid_hw/launch_gate.hpp):
//              ... --hardware --interface IFACE                           THE ROBOT: domain 0 on IFACE
//              ... --rehearsal [--domain 77]                              the robot's path, on loopback
// --posture: the posture stage (humanoid_hw/posture.hpp): from the measured posture, the gains rise without motion, a smooth,
//   bounded reference moves every joint to the deployment's standing posture, which is then held (at most hold_s, at most 120 s).
// --joint NAME --test pulse|step: one joint commanded (a torque pulse, or a small position step at low gain), every other one
//   damped (stage 2b). Its log (--log: host time of every command) and a g1_hw_observe --raw recording beside it are what stage 2b
//   analyses (delay, sign and scale of tau_est, friction); the analysis script is NOT written yet. No two-joint (ankle pitch and
//   roll together) test exists yet either.
// Independent of the locomotion controller: no MPC, no WBC, no estimator, no simulator. Before anything is sent, the launch
// gate of stage 2a (the stream, the revision, nobody else on rt/lowcmd by discovery and by traffic, the robot's motion controller
// released) and this program's start conditions (joints still, within range, the posture within reach), holding for 2 s; then
// the operator types the shown code and then POSTURE (or the joint's name; on loopback without --rehearsal the code alone).
// Only then is the command writer created. Every command passes the certifier, set to this program's own bounds (25 % above
// the session's, a second line). Every fault: damping for abort_damping_s, then the end (the writer's last word: damping).
// Nothing here ever moves on to standing or walking.
// Exit code: 0 done (hold time or test complete); 1 refused, nothing sent; 2 aborted by a fault; 5 the robot's motion controller
// became active or stopped answering (damping, then the end); 130 stopped by the operator.
#include "dds_common.hpp"
#include "humanoid_common/config.hpp"
#include "humanoid_hw/damping_session.hpp"
#include "humanoid_hw/dds_robot_io.hpp"
#include "humanoid_hw/deployment.hpp"
#include "humanoid_hw/launch_gate.hpp"
#include "humanoid_hw/ownership_monitor.hpp"
#include "humanoid_hw/posture.hpp"
#include "humanoid_model/robot_model.hpp"

#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <iostream>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace hc;

namespace {
volatile std::sig_atomic_t signalled = 0;
std::atomic<bool> g_asked{false}, g_confirmed{false};
std::vector<std::string> g_lines;
constexpr double kStillSpeed = 0.5, kMaxTilt = 0.5, kRangeMargin = 0.05, kMaxRun = 120.0;  // [rad/s, rad, rad, s]
constexpr double kCertifierMargin = 1.25;  // the certifier's bounds over the session's
}  // namespace

int main(int argc, char** argv) try {
  std::string deployment_dir, config, log_prefix, joint, test, iface = "lo";
  int domain = 77;
  bool posture_mode = false, hardware = false, rehearsal = false, dry_run = false, domain_given = false, iface_given = false;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (++i >= argc) throw std::runtime_error(a + " needs a value");
      return argv[i];
    };
    if (a == "--deployment") deployment_dir = next();
    else if (a == "--config") config = next();
    else if (a == "--posture") posture_mode = true;
    else if (a == "--joint") joint = next();
    else if (a == "--test") test = next();
    else if (a == "--log") log_prefix = next();
    else if (a == "--domain") domain = std::stoi(next()), domain_given = true;
    else if (a == "--hardware") hardware = true;
    else if (a == "--rehearsal") rehearsal = true;
    else if (a == "--interface") iface = next(), iface_given = true;
    else if (a == "--dry-run") dry_run = true;
    else throw std::runtime_error("unknown option " + a);
  }
  if (deployment_dir.empty() || config.empty()) throw std::runtime_error("--deployment DIR (the standing posture, the model) and --config posture.conf are required");
  if (posture_mode == !joint.empty()) throw std::runtime_error("either --posture or --joint NAME --test pulse|step");
  if (!joint.empty() && test != "pulse" && test != "step") throw std::runtime_error("--test pulse|step");
#if !HC_ROBOT_NETWORK
  if (hardware || rehearsal) throw std::runtime_error("this build cannot reach the robot's network (built without HC_ROBOT_NETWORK; preset robot)");
#endif
  if (hardware && rehearsal) throw std::runtime_error("either --hardware or --rehearsal");
  if (hardware && domain_given) throw std::runtime_error("--hardware uses the robot's domain 0: no --domain");
  if (hardware && !iface_given) throw std::runtime_error("--hardware needs --interface IFACE: there is no default");
  if (!hardware && iface_given) throw std::runtime_error("--interface only with --hardware: a simulation uses lo");
  if (!dry_run && !isatty(STDIN_FILENO)) throw std::runtime_error("the confirmation is typed in a terminal: stdin is not one");
  std::optional<hw::RobotNetwork> network;
#if HC_ROBOT_NETWORK
  if (hardware || rehearsal) network.emplace(hw::openRobotNetwork(iface, rehearsal, domain));
#endif
  if (network) domain = network->domain(), iface = network->interface();
  else hw::requireSimulationChannel(domain, iface);

  // The model and the target posture from the frozen deployment (the controller's standing posture), the bounds from the config.
  const common::Config rcfg0 = common::Config::fromFile(deployment_dir + "/robot.conf");
  const model::RobotModel robot(deployment_dir + "/" + rcfg0.getString("robot.urdf"), rcfg0.getDouble("robot.armature"));
  const auto& lim = robot.limits();
  const hw::Deployment deployment = hw::loadDeployment(deployment_dir, robot.jointNames(), lim.q_min, lim.q_max, lim.v_max, lim.effort);
  const Eigen::VectorXd target = robot.standingConfiguration(deployment.robot.getDouble("standing.hip_pitch"), deployment.robot.getDouble("standing.knee"),
                                                             deployment.robot.getDouble("standing.shoulder_roll")).tail(robot.kNj);
  hw::PostureSettings ps;
  hw::JointTestSettings js;
  if (posture_mode) {
    ps = hw::loadPostureSettings(config, robot.jointNames(), target);
    ps.hold_s = std::min(ps.hold_s, kMaxRun);
  } else {
    js = hw::loadJointTestSettings(config, robot.jointNames(), joint, test == "pulse" ? hw::JointTestSettings::Kind::Pulse : hw::JointTestSettings::Kind::Step);
  }
  const double kd_damping = posture_mode ? ps.kd_damping : js.kd_damping;
  std::printf("# target posture (model order):");
  for (Eigen::Index j = 0; j < robot.kNj; ++j) std::printf(" %.6f", target(j));
  std::printf("\n");
  // The certifier: this program's own envelope, 25 % above the session's bounds; damping with its damping gain.
  hw::DdsRobotIOSettings io_settings;
  io_settings.domain = domain;
  io_settings.interface = iface;
  const std::vector<int> slots = hw::slotsOf(robot.jointNames());
  for (std::size_t j = 0; j < slots.size(); ++j) {
    const auto i = static_cast<Eigen::Index>(j);
    hw::SlotLimits& l = io_settings.certifier.limits[static_cast<std::size_t>(slots[j])];
    l.used = true;
    l.q_min = static_cast<float>(lim.q_min(i) - kRangeMargin);
    l.q_max = static_cast<float>(lim.q_max(i) + kRangeMargin);
    const bool tested = !posture_mode && static_cast<int>(j) == js.joint;
    l.dq_max = static_cast<float>(posture_mode ? kCertifierMargin * ps.v_ref_max : 1e-6);
    l.tau_max = static_cast<float>(kCertifierMargin * (posture_mode ? ps.tau_max(i) : tested ? std::max(js.tau_max, js.amplitude) : 5.0));
    l.kp_max = static_cast<float>(posture_mode ? ps.kp(i) : tested ? js.kp : 0.0);
    l.kd_max = static_cast<float>(std::max(kd_damping, posture_mode ? ps.kd(i) : tested ? js.kd : kd_damping));
  }
  io_settings.certifier.damping_kd = static_cast<float>(kd_damping);
  io_settings.certifier.max_tilt_rad = kMaxTilt;
  io_settings.receiver.mode_machine = io_settings.certifier.mode_machine;

  // This program's start conditions: joints still, within their range, every joint within reach of the target.
  char detail[200] = "";
  auto startProblem = [&](const common::RobotObservation& o, bool motor_fault) -> const char* {
    Eigen::Index worst = 0;
    const double fastest = o.joints.dq.cwiseAbs().maxCoeff();
    const double beyond = std::max((o.joints.q - lim.q_max).maxCoeff(), (lim.q_min - o.joints.q).maxCoeff());
    const double travel = posture_mode ? (target - o.joints.q).cwiseAbs().maxCoeff(&worst) : 0.0;
    std::snprintf(detail, sizeof detail, "fastest joint %.2f rad/s, furthest from the target %.3f rad at %s", fastest, travel, robot.jointNames()[static_cast<std::size_t>(worst)].c_str());
    return fastest > kStillSpeed ? "joints are moving" : beyond > kRangeMargin ? "a joint is outside its range" : travel > ps.max_travel ? "a joint is too far from the standing posture"
           : motor_fault ? "a motor reports a fault code" : nullptr;
  };

  std::signal(SIGINT, [](int) { signalled = 1; });
  std::signal(SIGTERM, [](int) { signalled = 1; });
  std::signal(SIGHUP, [](int) { signalled = 1; });
  std::signal(SIGPIPE, SIG_IGN);
  // THE LAUNCH GATE (as stage 2a's; D-074): nothing can send before it ends with the operator's confirmation.
  std::optional<hw::RobotLink> robot_link;
  // The gate's observations stay until the end (D-075 review): checked again just before arming; the robot's motion controller
  // asked during the whole run.
  std::unique_ptr<hw::OwnershipMonitor> gate_monitor;
  const hw::DampingSettings gate_bounds;
  {
    const hw::DampingSettings& bounds = gate_bounds;
    hw::OwnershipMonitor::Settings ms;
    ms.domain = domain;
    ms.interface = iface;
    ms.network = network ? &*network : nullptr;
    ms.receiver = io_settings.receiver;
    gate_monitor = std::make_unique<hw::OwnershipMonitor>(robot.jointNames(), lim.q_min, lim.q_max, ms);  // no writer of ours yet: every LowCmd message is another's
    hw::OwnershipMonitor& monitor = *gate_monitor;
    std::mt19937 rng(static_cast<unsigned>(hw::monotonicNs()));
    const std::string code = std::to_string(1000 + rng() % 9000), word = posture_mode ? "POSTURE" : joint;
    g_lines = network ? std::vector<std::string>{code, word} : std::vector<std::string>{code};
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
    const std::string where = !network ? "loopback, domain " + std::to_string(domain)
                              : network->rehearsal() ? "REHEARSAL of the robot's path on loopback, domain " + std::to_string(domain)
                                                     : "THE ROBOT: interface " + iface + ", domain 0";
    std::printf("# g1_posture (%s): %s; deployment %s%s\n", where.c_str(), posture_mode ? "posture stage" : ("joint test: " + joint + ", " + test).c_str(), deployment.id.c_str(),
                dry_run ? "; DRY RUN: no writer will be created" : "");
    std::fflush(stdout);
    const std::int64_t gate_start = hw::monotonicNs();
    std::int64_t ok_since = -1, ready_ns = -1, next_tick = gate_start;
    hw::DampingInputs in;
    while (true) {
      next_tick += 2000000;
      apps::sleepUntil(next_tick);
      monitor.observe(in);
      in.now_ns = hw::monotonicNs();
      in.confirmed = g_confirmed.load();
      in.signal = signalled != 0;
      const char* bad = hw::ownershipNotOk(in, bounds.max_state_age_s, bounds.min_rate);
      const bool mine = bad == nullptr;
      if (mine) bad = startProblem(monitor.newest(), (in.state_faults & hw::kStateMotorFault) != 0);
      if (in.signal) {
        std::printf("not started: stopped by the operator\n");
        return 1;
      }
      if (ready_ns < 0) {
        if (bad != nullptr) {
          ok_since = -1;
          if (1e-9 * static_cast<double>(in.now_ns - gate_start) > bounds.wait_s) {
            std::printf("not started: %s%s%s%s, refusing to start\n", bad, mine ? " (" : "", mine ? detail : "", mine ? ")" : "");
            return 1;
          }
          continue;
        }
        if (ok_since < 0) ok_since = in.now_ns;
        if (1e-9 * static_cast<double>(in.now_ns - ok_since) < bounds.settle_s) continue;
        ready_ns = in.now_ns;
        if (dry_run) {
          std::printf("\nDRY RUN, READY: stream, revision, ankle mode, nobody else on rt/lowcmd, the motion controller released, start conditions (%s).\n"
                      "No writer was created and nothing was sent.\n", detail);
          return 0;
        }
        g_asked = true;
        if (network)
          std::printf("\nREADY: stream, revision, ankle mode, nobody else on rt/lowcmd, the motion controller released, start conditions (%s).\n"
                      "Robot fully supported, feet free, emergency stop in hand? Type %s and Enter, then %s and Enter, to start (Ctrl-C stops).\n", detail, code.c_str(), word.c_str());
        else
          std::printf("\nREADY: stream, revision, ankle mode, nobody else on rt/lowcmd, the motion controller released, start conditions (%s).\n"
                      "Robot fully supported, feet free, emergency stop in hand? Type %s and Enter to start (Ctrl-C stops).\n", detail, code.c_str());
        std::fflush(stdout);
        continue;
      }
      if (bad != nullptr) {
        std::printf("not started: %s after READY, refusing to start\n", bad);
        return 1;
      }
      if (!in.confirmed) {
        if (1e-9 * static_cast<double>(in.now_ns - ready_ns) > bounds.confirm_s) {
          std::printf("not started: no confirmation within %.0f s\n", bounds.confirm_s);
          return 1;
        }
        continue;
      }
#if HC_ROBOT_NETWORK
      if (network) robot_link.emplace(hw::grantRobotLink(*network, in, bounds.max_state_age_s, bounds.min_rate));  // the only one in this program
#endif
      break;
    }
  }
  io_settings.link = robot_link ? &*robot_link : nullptr;
  std::printf("# confirmed: the command writer is created now\n");
  std::fflush(stdout);
  hw::DdsRobotIO io(robot.jointNames(), lim.q_min, lim.q_max, io_settings);
  common::RobotObservation obs;
  obs.joints.resize(robot.kNj);
  for (const std::int64_t t0 = hw::monotonicNs(); io.link().timing.used < 50 || !io.read(obs);) {
    if (hw::monotonicNs() - t0 > 5000000000 || signalled) {
      std::printf("not started: no usable state stream after the confirmation\n");
      return 1;
    }
    apps::sleepUntil(hw::monotonicNs() + 2000000);
  }
  if (const char* why = startProblem(obs, (io.link().faults & hw::kStateMotorFault) != 0)) {  // again, on the newest state
    std::printf("not started: %s (%s)\n", why, detail);
    return 1;
  }
  {  // the gate's conditions once more: our writer exists but has sent nothing, so every LowCmd message still is another's
    hw::DampingInputs in;
    gate_monitor->observe(in);
    in.now_ns = hw::monotonicNs();
    if (const char* bad = hw::ownershipNotOk(in, gate_bounds.max_state_age_s, gate_bounds.min_rate)) {
      std::printf("not armed: %s (checked again just before arming)\n", bad);
      return 1;
    }
  }
  io.requestArm();
  for (const std::int64_t t0 = hw::monotonicNs(); !io.writerStatus().armed;) {
    if (signalled || hw::monotonicNs() - t0 > 3000000000) {
      io.requestDisarm();
      std::printf("not armed: %s\n", io.foreignPublishers() > 0 ? "another publisher on rt/lowcmd" : signalled ? "interrupted" : "no fresh, upright state of the expected robot");
      return 1;
    }
    apps::sleepUntil(hw::monotonicNs() + 2000000);
  }
  // The session starts from the state measured now, after arming (its start posture is where the joints are).
  io.read(obs);
  if (const char* why = startProblem(obs, (io.link().faults & hw::kStateMotorFault) != 0)) {
    io.requestDisarm();
    std::printf("not started: %s (%s), after arming; nothing was sent\n", why, detail);
    return 1;
  }
  std::unique_ptr<hw::PostureSession> posture;
  std::unique_ptr<hw::JointTestSession> joint_test;
  if (posture_mode) posture = std::make_unique<hw::PostureSession>(ps, obs.joints.q);
  else joint_test = std::make_unique<hw::JointTestSession>(js, obs.joints.q);
  std::printf("ACTIVE: %s\n", posture_mode ? "posture stage" : "joint test");
  std::fflush(stdout);
  struct Row {
    double t, max_error, tau_pred, commanded;
    int phase;
    std::uint64_t seq;
    std::int64_t ns;  // host monotonic time of the write (matches g1_hw_observe --raw recordings)
  };
  std::vector<Row> rows;
  rows.reserve(static_cast<std::size_t>(500.0 * (kMaxRun + 10.0)));
  common::MotorCommand cmd;
  cmd.resize(robot.kNj);
  const std::int64_t epoch = hw::monotonicNs();
  std::int64_t next = epoch;
  int dead = 0, mode_unknown_ticks = 0;
  bool stopped = false;
  hw::DampingInputs run_in;
  const char* mode_lost = nullptr;
  hw::PosturePhase shown = hw::PosturePhase::Ramp;
  // The operator's messages come from another thread: the 2 ms loop neither prints nor blocks.
  std::atomic<int> announce{-1};
  std::atomic<const char*> announce_reason{""};
  std::atomic<bool> announcer_quit{false};
  // During the hold, once a second: the joint furthest from the target (settled needs every joint within settled_error): a joint
  // that friction keeps away from it shows here, by name, before stage 4 depends on it.
  std::atomic<bool> holding{false}, held_settled{false};
  std::atomic<double> held_error{0.0};
  std::atomic<int> held_joint{0};
  std::thread announcer;
  struct Joiner {  // joins the message thread on every way out, also an exception (else: no last damping, D-075 review)
    std::atomic<bool>& quit;
    std::thread& t;
    ~Joiner() {
      quit = true;
      if (t.joinable()) t.join();
    }
  } joiner{announcer_quit, announcer};
  announcer = std::thread([&] {
    std::int64_t next_held = 0;
    while (!announcer_quit.load()) {
      const int a = announce.exchange(-1);
      if (a >= 0) {
        std::printf("%s: %s\n", hw::postureName(static_cast<hw::PosturePhase>(a)), announce_reason.load());
        std::fflush(stdout);
      }
      if (holding.load() && hw::monotonicNs() >= next_held) {
        std::printf("  held: furthest from the target %.3f rad at %s; settled %s (every joint within %.2f rad)\n", held_error.load(),
                    robot.jointNames()[static_cast<std::size_t>(held_joint.load())].c_str(), held_settled.load() ? "yes" : "NO", ps.settled_error);
        std::fflush(stdout);
        next_held = hw::monotonicNs() + 1000000000;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });
  while (true) {
    next += 2000000;
    apps::sleepUntil(next);
    const std::int64_t now = hw::monotonicNs();
    if (now - next > 2000000) next = now;  // fallen behind by more than a tick: the schedule starts again here, no catch-up
    const double t = 1e-9 * static_cast<double>(now - epoch);
    const bool have = io.read(obs);
    // The robot's motion controller, asked every 0.5 s during the run: active, or no answer for 3 s, ends it (damping, then the end).
    gate_monitor->observe(run_in);
    mode_unknown_ticks = run_in.mode_released < 0 ? mode_unknown_ticks + 1 : 0;
    if (mode_lost == nullptr && (run_in.mode_released == 0 || mode_unknown_ticks > 1500)) {
      mode_lost = run_in.mode_released == 0 ? "the robot's motion controller reports itself active" : "the robot's motion controller has not answered for 3 s";
      if (posture) posture->stop(mode_lost);
      else joint_test->stop(mode_lost);
    }
    const double age = have ? 1e-9 * static_cast<double>(now - io.stateInfo().receive_ns) : 1e9;
    const bool motor_fault = (io.link().faults & hw::kStateMotorFault) != 0;
    if (signalled && !stopped) {
      stopped = true;
      if (posture) posture->stop("stopped by the operator");
      else joint_test->stop("stopped by the operator");
    }
    if (posture) posture->tick(t, have, age, motor_fault, obs.joints, cmd);
    else joint_test->tick(t, have, age, motor_fault, obs.joints, cmd);
    const hw::PosturePhase phase = posture ? posture->phase() : joint_test->phase();
    if (phase == hw::PosturePhase::Ended || t > kMaxRun) break;
    if (posture) {  // the hold's display (no allocation: a reduction over an expression)
      Eigen::Index worst = 0;
      held_error.store((target - obs.joints.q).cwiseAbs().maxCoeff(&worst));
      held_joint.store(static_cast<int>(worst));
      held_settled.store(posture->settled());
      holding.store(phase == hw::PosturePhase::Hold);
    }
    io.write(cmd);
    if (rows.size() < rows.capacity())
      rows.push_back({t, posture ? posture->maxError() : std::abs(obs.joints.q(js.joint) - cmd.q_des(js.joint)),
                      posture ? posture->predictedTorque().cwiseAbs().maxCoeff() : joint_test->commandedTorque(), joint_test ? joint_test->commandedTorque() : 0.0,
                      static_cast<int>(phase), io.lastCommand(), hw::monotonicNs()});
    if (phase != shown) {
      shown = phase;
      announce_reason.store(posture ? posture->reason() : joint_test->reason());
      announce.store(static_cast<int>(phase));
    }
    if (!io.writerStatus().armed && ++dead > 500) break;  // the certifier replaced everything by damping for 1 s: over
  }
  io.stop();  // damping is the last word, at once: before anything that may take time (the certifier would otherwise see the last
              // command age and turn it into damping itself, latching a fault)
  announcer_quit = true;
  announcer.join();
  const bool aborted = posture ? posture->aborted() : joint_test->aborted();
  const hw::WriterStatus w = io.writerStatus();
  std::printf("ENDED: %s | commands certified %ld, damped %ld (%s) | reason: %s\n", aborted ? "aborted" : stopped ? "stopped by the operator" : "done", w.certified, w.damped,
              hw::describeCommandFaults(w.latched_faults).c_str(), posture ? posture->reason() : joint_test->reason());
  if (posture) std::printf("posture: move %.2f s, settled %s, last error %.4f rad\n", posture->moveDuration(), posture->settled() ? "yes" : "no", posture->maxError());
  if (!log_prefix.empty()) {
    std::FILE* f = std::fopen((log_prefix + ".posture.csv").c_str(), "w");
    if (!f) {
      std::printf("could not write %s.posture.csv\n", log_prefix.c_str());  // reported; the exit code stays the run's
    } else {
      std::fprintf(f, "t,phase,max_error,tau_pred,commanded,command,ns\n");
      for (const Row& r : rows)
        std::fprintf(f, "%.4f,%d,%.5f,%.4f,%.4f,%llu,%lld\n", r.t, r.phase, r.max_error, r.tau_pred, r.commanded, static_cast<unsigned long long>(r.seq), static_cast<long long>(r.ns));
      std::fclose(f);
    }
  }
  if (mode_lost != nullptr) {
    std::printf("ENDED: %s\n", mode_lost);
    return 5;
  }
  if (!w.armed && !aborted && !stopped && w.latched_faults != 0) return 2;  // the certifier ended it
  return aborted ? 2 : stopped ? 130 : 0;
} catch (const std::exception& e) {
  std::fprintf(stderr, "%s: %s\n", argv[0], e.what());
  return 1;
}
