// g1_dds_plant: the MuJoCo G1 behind Unitree's DDS topics, in real time (M12). It stands in for the robot: publishes
// rt/lowstate, obeys rt/lowcmd. Loopback only. Not a model of the firmware: what that does with a bad checksum or when
// commands stop is unknown; here a bad checksum is ignored and the last command is held.
//   g1_dds_plant [--domain 77] [--duration 20] [--config simulation.conf] [--set simulation.key=value ...] [--publish-ms 2]
//                [--robot-stream]       messages as the physical robot sends them (recorded 2026-12-16, docs/HARDWARE_FINDINGS.md):
//                                       every 0.950 ms with jitter, tick = its clock in whole milliseconds before the jitter (every
//                                       twentieth message repeats a tick, with new data), IMU values that repeat now and then
//                                       Without it, or with --publish-ms: every --publish-ms, tick = number of the state
//                [--push T0 DUR FX FY FZ] [--mode-machine 4] [--mode-pr 0] [--clock-ppm P] [--cpu C] [--mlock] [--log PREFIX]
//                [--show-joints T0 S]   while held still: each joint in slot order moves once in S seconds, from T0 after the
//                                       start (to rehearse g1_hw_observe --guide)
//                [--fault KIND T0 DUR PARAM] ...   on the published states, from T0 for DUR seconds:
//                    silence 0      none sent                     freeze 0       the same message again and again
//                    drop N         missing in every Nth slot     duplicate N    sent twice in every Nth slot
//                    corrupt N      bad checksum in every Nth     delay MS       sent MS later, in order
//                    motor SLOT     that motor reports a fault code
//                    (slots: 2 ms of the robot's clock, the control period, whatever the number of messages in them)
// The robot is held still in the standing posture (physics paused, states published) until the first command that is not
// damping; times count from that release. --clock-ppm: the robot's clock runs this much slower than the host's (its 2 ms last
// longer). An independent witness of the controller: it counts the commands that arrive per state it sent, and --log writes
// PREFIX.published.csv and PREFIX.commands.csv.
#include "dds_common.hpp"
#include "humanoid_common/config.hpp"
#include "humanoid_common/triple_buffer.hpp"
#include "humanoid_hw/command_certifier.hpp"
#include "humanoid_hw/dds_robot_io.hpp"
#include "humanoid_hw/low_cmd_channel.hpp"
#include "humanoid_hw/low_state_observer.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mujoco/simulator.hpp"
#include "sim_config.hpp"

#include <pthread.h>
#include <sys/mman.h>

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <deque>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace hc;

int main(int argc, char** argv) try {
  std::string config = std::string(HC_G1_CONFIG_DIR) + "/simulation.conf";
  std::vector<std::string> overrides;
  int domain = 77, mode_machine = hw::kModeMachine23DofRev10, mode_pr = 0, publish_ms = 2;
  double duration = 20.0, wait_s = 30.0;
  double push[5] = {-1, 0, 0, 0, 0}, clock_ppm = 0.0, show[2] = {-1, 0};
  int cpu = -1;
  bool lock_memory = false, robot_stream = false, fixed_rate = false;
  std::string log_prefix;
  struct Fault {
    std::string kind;
    double t0 = 0, duration = 0, param = 0;
  };
  std::vector<Fault> faults;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (++i >= argc) throw std::runtime_error(a + " needs a value");
      return argv[i];
    };
    auto many = [&](double* v, int n) {
      for (int k = 0; k < n; ++k) v[k] = std::stod(next());
    };
    if (a == "--domain") domain = std::stoi(next());
    else if (a == "--duration") duration = std::stod(next());
    else if (a == "--wait") wait_s = std::stod(next());
    else if (a == "--config") config = next();
    else if (a == "--set") overrides.push_back(next());
    else if (a == "--publish-ms") publish_ms = std::stoi(next()), fixed_rate = true;
    else if (a == "--mode-machine") mode_machine = std::stoi(next());
    else if (a == "--mode-pr") mode_pr = std::stoi(next());
    else if (a == "--log") log_prefix = next();
    else if (a == "--clock-ppm") clock_ppm = std::stod(next());
    else if (a == "--cpu") cpu = std::stoi(next());
    else if (a == "--mlock") lock_memory = true;
    else if (a == "--robot-stream") robot_stream = true;
    else if (a == "--fault") {
      Fault f;
      f.kind = next();
      f.t0 = std::stod(next());
      f.duration = std::stod(next());
      f.param = std::stod(next());
      if (f.kind != "silence" && f.kind != "freeze" && f.kind != "drop" && f.kind != "duplicate" && f.kind != "corrupt" && f.kind != "delay" && f.kind != "motor")
        throw std::runtime_error("unknown --fault kind " + f.kind);
      faults.push_back(f);
    }
    else if (a == "--push") many(push, 5);
    else if (a == "--show-joints") many(show, 2);
    else throw std::runtime_error("unknown option " + a);
  }
  if (fixed_rate) robot_stream = false;
  common::Config cfg = common::Config::fromFile(config);
  for (const auto& o : overrides) {
    const auto eq = o.find('=');
    if (eq == std::string::npos) throw std::runtime_error("--set expects section.key=value");
    cfg.set(o.substr(0, eq), o.substr(eq + 1));
  }
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  const model::RobotModel robot(desc + "/" + cfg.getString("robot.urdf"), cfg.getDouble("robot.armature"));
  sim::Simulator sim(desc + "/" + cfg.getString("robot.mjcf"), HC_G1_MESH_DIR, robot.model(), robot.limits().effort, simulatorOptions(cfg));
  Eigen::VectorXd q0 = robot.standingConfiguration(cfg.getDouble("standing.hip_pitch"), cfg.getDouble("standing.knee"), cfg.getDouble("standing.shoulder_roll"));
  q0(2) += cfg.getDouble("standing.clearance");
  sim.reset(q0, Eigen::VectorXd::Zero(robot.model().nv));
  if (std::abs(sim.model().opt.timestep - 0.001) > 1e-12) throw std::runtime_error("g1_dds_plant: 1 ms physics steps expected");
  const std::vector<int> slots = hw::slotsOf(robot.jointNames());

  struct Received {
    hw::LowCmdImage image;
    std::int64_t ns = 0;
  };
  common::TripleBuffer<Received> commands;
  std::atomic<long> received{0}, bad_checksum{0};
  const auto capacity = static_cast<std::size_t>(1200.0 * duration) + 1000;
  apps::Samples command_interval(capacity), reaction(capacity), lateness(capacity), publish_late(capacity);
  std::int64_t last_command = 0;
  struct Published {
    std::uint32_t tick = 0;
    double t = 0;
    std::int64_t planned_ns = 0, sent_ns = 0, done_ns = 0;
    hw::ThreadCounters thread;
  };
  std::vector<Published> published_log;
  std::vector<std::pair<std::int64_t, int>> command_log;  // receive time, damping
  if (!log_prefix.empty()) {
    published_log.reserve(capacity);
    command_log.reserve(2 * capacity);
  }
  std::atomic<int> commands_since_state{0};
  long per_state[3] = {0, 0, 0};  // states followed by no, one, more commands before the next state
  std::atomic<std::int64_t> last_state{0};
  std::atomic<bool> released{false};
  auto channel = std::make_unique<hw::SimulatedRobotChannel>(domain, "lo", [&](const hw::LowCmdImage& c, std::int64_t t) {  // SDK thread
    ++received;
    if (hw::crcOf(c) != c.crc) {
      ++bad_checksum;
      return;
    }
    ++commands_since_state;
    if (released && command_log.size() < command_log.capacity()) command_log.emplace_back(t, hw::CommandCertifier::isDamping(c));
    if (released) {
      if (last_command != 0) command_interval.add(1e-6 * static_cast<double>(t - last_command));
      reaction.add(1e-6 * static_cast<double>(t - last_state.load()));
    }
    last_command = t;
    commands.back() = {c, t};
    commands.publish();
  });
  common::MotorCommand cmd;
  cmd.resize(robot.kNj);
  auto fault = [&](const char* kind, double at) -> const Fault* {  // the active fault of this kind
    for (const Fault& f : faults)
      if (f.kind == kind && at >= f.t0 && at < f.t0 + f.duration) return &f;
    return nullptr;
  };
  auto every = [](const Fault* f, long count) { return f != nullptr && count % std::max(1L, std::lround(f->param)) == 0; };
  if (cpu >= 0) {
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(static_cast<std::size_t>(cpu), &set);
    if (pthread_setaffinity_np(pthread_self(), sizeof set, &set) != 0) throw std::runtime_error("cannot pin the plant");
  }
  if (lock_memory && mlockall(MCL_CURRENT | MCL_FUTURE) != 0) throw std::runtime_error("mlockall failed (ulimit -l)");
  const auto step_ns = static_cast<std::int64_t>(std::llround(1e6 * (1.0 + 1e-6 * clock_ppm)));
  std::deque<std::pair<std::int64_t, hw::LowStateImage>> delayed;  // due time, message
  std::printf("# plant: %s\n# waiting for a command (domain %d, lo)\n", sim.describe().c_str(), domain);
  std::fflush(stdout);

  hw::LowStateImage state;
  std::uint32_t tick = 0;
  std::int64_t next = hw::monotonicNs();
  const std::int64_t wait_end = next + static_cast<std::int64_t>(1e9 * wait_s);
  bool have_command = false, damping = true, fell = false;
  double t_fall = -1.0, t_damping = -1.0, max_tilt = 0.0, t = 0.0;
  long overruns = 0, not_finite = 0, beyond_limits = 0;
  Eigen::VectorXd asked(robot.kNj);
  const Eigen::VectorXd no_limit = Eigen::VectorXd::Constant(robot.kNj, 1e12);
  const std::int64_t t_start = next;
  constexpr double kMessagePeriod = 0.95003;  // [ms of the robot's clock] --robot-stream, measured
  long last_slot = -1, messages = 0;
  std::int64_t message_due = next;
  std::mt19937_64 stream_rng(20261216);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  std::normal_distribution<double> normal(0.0, 1.0);
  auto publishState = [&](std::int64_t planned, long step) {
    const common::RobotObservation& o = sim.observe();
    const long slot = static_cast<long>((planned - t_start) / (2 * step_ns));
    if (!fault("freeze", t)) {
      tick = robot_stream ? 1000 + static_cast<std::uint32_t>(kMessagePeriod * static_cast<double>(messages)) : tick + 1;
      const hw::ImuImage imu_before = state.imu;
      state.version = {0, 0};
      state.tick = tick;
      hw::packState(o, slots, static_cast<std::uint8_t>(mode_machine), state);
      state.mode_pr = static_cast<std::uint8_t>(mode_pr);
      if (robot_stream && messages > 0) {  // measured shares of messages with new values: gyro 0.85 (and quaternion), accelerometer 0.70
        const bool new_gyro = uniform(stream_rng) < 0.85, new_accel = new_gyro && uniform(stream_rng) < 0.82;
        if (!new_gyro) state.imu.gyroscope = imu_before.gyroscope, state.imu.quaternion = imu_before.quaternion;
        if (!new_accel) state.imu.accelerometer = imu_before.accelerometer;
      }
      for (auto& m : state.motor) m.motorstate = 0;
      if (const Fault* f = fault("motor", t)) state.motor.at(static_cast<std::size_t>(f->param)).motorstate = 1;
      if (!released && show[0] >= 0.0) {  // a hand moves one joint: out and back in the middle half of its time
        const double since = 1e-3 * static_cast<double>(step) - show[0], in = std::fmod(std::max(0.0, since), show[1]) / show[1];
        const auto j = static_cast<std::size_t>(std::max(0.0, since) / show[1]);
        if (since >= 0.0 && j < slots.size() && in > 0.25 && in < 0.75) {
          auto& m = state.motor[static_cast<std::size_t>(slots[j])];  // the model's joint order is the slot order
          m.q += static_cast<float>(0.2 * std::sin(2.0 * M_PI * (in - 0.25)));
          m.dq += static_cast<float>(0.2 * 2.0 * M_PI / show[1] * std::cos(2.0 * M_PI * (in - 0.25)));
        }
      }
    }
    if (slot != last_slot) {
      if (released) ++per_state[std::min(2, commands_since_state.exchange(0))];
      else commands_since_state = 0;
      last_slot = slot;
    }
    auto send = [&](hw::LowStateImage& m) {  // stamped when it really leaves
      const std::int64_t now = hw::monotonicNs();
      m.reserve = apps::stampReserve(now);
      last_state.store(now);
      if (every(fault("corrupt", t), slot)) {  // a damaged packet: the checksum does not fit
        m.crc = hw::crcOf(m) ^ 1u;
        channel->publishRaw(m);
      } else {
        channel->publish(m);
      }
      publish_late.add(1e-3 * static_cast<double>(now - planned));
      if (published_log.size() < published_log.capacity()) published_log.push_back({m.tick, t, planned, now, hw::monotonicNs(), hw::threadCounters()});
    };
    const Fault* late = fault("delay", t);
    if (late != nullptr) delayed.emplace_back(planned + static_cast<std::int64_t>(1e6 * late->param), state);
    else if (!fault("silence", t) && !every(fault("drop", t), slot)) {
      delayed.clear();  // overtaken
      send(state);
      if (every(fault("duplicate", t), slot)) send(state);
    }
    while (!delayed.empty() && delayed.front().first <= planned) {
      send(delayed.front().second);
      delayed.pop_front();
    }
    if (released) {
      const auto g = sim.groundTruth();
      const double tilt = std::acos(std::clamp(1.0 - 2.0 * (g.q(3) * g.q(3) + g.q(4) * g.q(4)), -1.0, 1.0));  // quaternion (x, y, z, w)
      max_tilt = std::max(max_tilt, tilt);
      if (!fell && (g.q(2) < 0.5 || tilt > 0.8)) {
        fell = true;
        t_fall = t;
      }
    }
  };
  for (long step = 0;; ++step) {
    if (commands.update()) {
      const hw::LowCmdImage& c = commands.front().image;
      damping = hw::CommandCertifier::isDamping(c);
      if (!released && !damping) {
        released = true;
        std::printf("# released\n");
        std::fflush(stdout);
      }
      if (released && damping && t_damping < 0.0) t_damping = sim.time();
      hw::unpackCommand(c, slots, cmd);
      // The robot's own opinion of the command, independent of the certifier: finite, and within the URDF's torque limits at
      // the true joint state (without the clamp of the simulated motors).
      const bool finite = cmd.q_des.allFinite() && cmd.dq_des.allFinite() && cmd.kp.allFinite() && cmd.kd.allFinite() && cmd.tau_ff.allFinite();
      if (!finite) ++not_finite;
      else if (!damping) {
        common::motorTorque(cmd, sim.observe().joints.q, sim.observe().joints.dq, no_limit, asked);
        if (((asked.array().abs() - robot.limits().effort.array()) > 1e-3).any()) ++beyond_limits;
      }
      have_command = true;
    }
    if (released && have_command) {
      t = sim.time();
      Eigen::Matrix<double, 6, 1> w = Eigen::Matrix<double, 6, 1>::Zero();
      if (push[0] >= 0.0 && t >= push[0] && t < push[0] + push[1]) w.head<3>() << push[2], push[3], push[4];
      sim.setExternalWrench("pelvis", w);
      sim.setCommand(cmd);
      sim.step();
      t = sim.time();
    }
    if (!robot_stream) {
      if (step % publish_ms == 0) publishState(next, step);
    } else {  // every message due before the next physics step
      while (message_due < next + step_ns) {
        apps::sleepUntil(message_due);
        publishState(message_due, step);
        ++messages;
        const double jitter_ns = 4e4 * std::clamp(normal(stream_rng), -3.0, 3.0);  // the loopback and this computer add theirs
        message_due = std::max(message_due + step_ns / 4, t_start + static_cast<std::int64_t>(kMessagePeriod * static_cast<double>(messages) * static_cast<double>(step_ns) + jitter_ns));
      }
    }
    if (released && t >= duration - 1e-9) break;
    if (!released && hw::monotonicNs() > wait_end) {
      std::printf("no command within %.0f s\n", wait_s);
      return 1;
    }
    next += step_ns;
    const double late = apps::sleepUntil(next);
    if (released) lateness.add(late);
    if (late > 1000.0) ++overruns;
  }
  channel.reset();  // no more callbacks: the samples are ours
  const auto g = sim.groundTruth();
  const double heading = std::atan2(2.0 * (g.q(6) * g.q(5) + g.q(3) * g.q(4)), 1.0 - 2.0 * (g.q(4) * g.q(4) + g.q(5) * g.q(5)));
  std::printf("plant result: %s", fell ? "FELL" : "upright");
  if (fell) std::printf(" at %.3f s", t_fall);
  std::printf(" | %.2f s simulated | final position x %.3f y %.3f z %.3f m, heading %.3f rad | largest tilt %.3f rad | %s", sim.time(), g.q(0), g.q(1), g.q(2), heading, max_tilt,
              t_damping >= 0.0 ? "damping received first at " : "no damping received");
  if (t_damping >= 0.0) std::printf("%.3f s", t_damping);
  std::printf("\ncommands received %ld, with a bad checksum %ld, not finite %ld, beyond the URDF's torque limits %ld | steps that started more than 1 ms late %ld\n", received.load(), bad_checksum.load(), not_finite, beyond_limits, overruns);
  const long states = per_state[0] + per_state[1] + per_state[2];
  std::printf("commands per 2 ms slot of the robot: none %ld (%.3f %%), one %ld, more %ld | robot clock %+.0f ppm\n", per_state[0],
              100.0 * static_cast<double>(per_state[0]) / std::max(1.0, static_cast<double>(states)), per_state[1], per_state[2], clock_ppm);
  command_interval.print("interval between commands", "ms");
  publish_late.print("state sent after its planned time", "us");
  reaction.print("command after the newest state was sent", "ms");
  lateness.print("plant step lateness", "us");
  if (!log_prefix.empty()) {
    std::FILE* f = std::fopen((log_prefix + ".published.csv").c_str(), "w");
    if (!f) throw std::runtime_error("cannot write " + log_prefix + ".published.csv");
    std::fprintf(f, "robot_tick,t,planned_ns,sent_ns,done_ns,majflt,minflt,nivcsw,slot_ns,tick_ns\n");
    for (const Published& x : published_log)
      std::fprintf(f, "%u,%.3f,%lld,%lld,%lld,%ld,%ld,%ld,%lld,%lld\n", x.tick, x.t, static_cast<long long>(x.planned_ns), static_cast<long long>(x.sent_ns), static_cast<long long>(x.done_ns),
                   x.thread.major_faults, x.thread.minor_faults, x.thread.involuntary_switches, static_cast<long long>(2 * step_ns), static_cast<long long>(robot_stream ? step_ns : publish_ms * step_ns));
    std::fclose(f);
    f = std::fopen((log_prefix + ".commands.csv").c_str(), "w");
    if (!f) throw std::runtime_error("cannot write " + log_prefix + ".commands.csv");
    std::fprintf(f, "receive_ns,damping\n");
    for (const auto& [ns, damped] : command_log) std::fprintf(f, "%lld,%d\n", static_cast<long long>(ns), damped);
    std::fclose(f);
  }
  return fell ? 3 : 0;
} catch (const std::exception& e) {
  std::fprintf(stderr, "%s: %s\n", argv[0], e.what());
  return 1;
}
