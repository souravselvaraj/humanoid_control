// g1_dds_plant: the MuJoCo G1 behind Unitree's DDS topics, in real time (M12). It stands in for the robot: publishes
// rt/lowstate, obeys rt/lowcmd. Loopback only. Not a model of the firmware: what that does with a bad checksum or when
// commands stop is unknown; here a bad checksum is ignored and the last command is held.
//   g1_dds_plant [--domain 77] [--duration 20] [--config simulation.conf] [--set simulation.key=value ...] [--publish-ms 2]
//                [--push T0 DUR FX FY FZ] [--silence T0 DUR] [--freeze T0 DUR] [--corrupt T0 DUR] [--mode-machine 4] [--csv FILE]
// The robot is held still in the standing posture (physics paused, states published) until the first command that is not
// damping; times count from that release.
#include "dds_common.hpp"
#include "humanoid_common/config.hpp"
#include "humanoid_common/triple_buffer.hpp"
#include "humanoid_hw/command_certifier.hpp"
#include "humanoid_hw/low_cmd_channel.hpp"
#include "humanoid_hw/low_state_observer.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mujoco/simulator.hpp"
#include "sim_config.hpp"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using namespace hc;

int main(int argc, char** argv) try {
  std::string config = std::string(HC_G1_CONFIG_DIR) + "/simulation.conf", csv_path;
  std::vector<std::string> overrides;
  int domain = 77, mode_machine = hw::kModeMachine23DofRev10, publish_ms = 2;
  double duration = 20.0, wait_s = 30.0;
  double push[5] = {-1, 0, 0, 0, 0}, silence[2] = {-1, 0}, freeze[2] = {-1, 0}, corrupt[2] = {-1, 0};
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
    else if (a == "--publish-ms") publish_ms = std::stoi(next());
    else if (a == "--mode-machine") mode_machine = std::stoi(next());
    else if (a == "--csv") csv_path = next();
    else if (a == "--push") many(push, 5);
    else if (a == "--silence") many(silence, 2);
    else if (a == "--freeze") many(freeze, 2);
    else if (a == "--corrupt") many(corrupt, 2);
    else throw std::runtime_error("unknown option " + a);
  }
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
  const auto capacity = static_cast<std::size_t>(1000.0 * duration) + 1000;
  apps::Samples command_interval(capacity), reaction(capacity), lateness(capacity);
  std::int64_t last_command = 0;
  std::atomic<std::int64_t> last_state{0};
  std::atomic<bool> released{false};
  auto channel = std::make_unique<hw::SimulatedRobotChannel>(domain, "lo", [&](const hw::LowCmdImage& c, std::int64_t t) {  // SDK thread
    ++received;
    if (hw::crcOf(c) != c.crc) {
      ++bad_checksum;
      return;
    }
    if (released) {
      if (last_command != 0) command_interval.add(1e-6 * static_cast<double>(t - last_command));
      reaction.add(1e-6 * static_cast<double>(t - last_state.load()));
    }
    last_command = t;
    commands.back() = {c, t};
    commands.publish();
  });
  std::FILE* csv = csv_path.empty() ? nullptr : std::fopen(csv_path.c_str(), "w");
  if (csv) std::fprintf(csv, "t,x,y,z,tilt,command_age_ms,damping\n");
  common::MotorCommand cmd;
  cmd.resize(robot.kNj);
  auto within = [](const double* w, double t) { return w[0] >= 0.0 && t >= w[0] && t < w[0] + w[1]; };
  std::printf("# plant: %s\n# waiting for a command (domain %d, lo)\n", sim.describe().c_str(), domain);
  std::fflush(stdout);

  hw::LowStateImage state;
  std::uint32_t tick = 0;
  std::int64_t next = hw::monotonicNs();
  const std::int64_t wait_end = next + static_cast<std::int64_t>(1e9 * wait_s);
  bool have_command = false, damping = true, fell = false;
  double t_fall = -1.0, t_damping = -1.0, max_tilt = 0.0, t = 0.0;
  long overruns = 0;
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
      for (std::size_t j = 0; j < slots.size(); ++j) {
        const auto& m = c.motor[static_cast<std::size_t>(slots[j])];
        const auto i = static_cast<Eigen::Index>(j);
        const double on = m.mode == 1 ? 1.0 : 0.0;
        cmd.q_des(i) = static_cast<double>(m.q);
        cmd.dq_des(i) = static_cast<double>(m.dq);
        cmd.kp(i) = on * static_cast<double>(m.kp);
        cmd.kd(i) = on * static_cast<double>(m.kd);
        cmd.tau_ff(i) = on * static_cast<double>(m.tau);
      }
      have_command = true;
    }
    if (released && have_command) {
      t = sim.time();
      Eigen::Matrix<double, 6, 1> w = Eigen::Matrix<double, 6, 1>::Zero();
      if (within(push, t)) w.head<3>() << push[2], push[3], push[4];
      sim.setExternalWrench("pelvis", w);
      sim.setCommand(cmd);
      sim.step();
      t = sim.time();
    }
    if (step % publish_ms == 0) {
      const common::RobotObservation& o = sim.observe();
      if (!within(freeze, t)) {
        ++tick;
        state.version = {0, 0};
        state.mode_machine = static_cast<std::uint8_t>(mode_machine);
        state.tick = tick;
        for (int k = 0; k < 4; ++k) state.imu.quaternion[static_cast<std::size_t>(k)] = static_cast<float>(o.imu.quat_wxyz(k));
        for (int k = 0; k < 3; ++k) {
          state.imu.gyroscope[static_cast<std::size_t>(k)] = static_cast<float>(o.imu.gyro(k));
          state.imu.accelerometer[static_cast<std::size_t>(k)] = static_cast<float>(o.imu.accel(k));
        }
        for (std::size_t j = 0; j < slots.size(); ++j) {
          auto& m = state.motor[static_cast<std::size_t>(slots[j])];
          const auto i = static_cast<Eigen::Index>(j);
          m.mode = 1;
          m.q = static_cast<float>(o.joints.q(i));
          m.dq = static_cast<float>(o.joints.dq(i));
          m.tau_est = static_cast<float>(o.joints.tau(i));
        }
      }
      if (!within(silence, t)) {
        const std::int64_t now = hw::monotonicNs();
        state.reserve = apps::stampReserve(now);
        last_state.store(now);
        if (within(corrupt, t)) {  // the checksum of another message: what a damaged packet looks like
          hw::LowStateImage bad = state;
          bad.crc = hw::crcOf(state) ^ 1u;
          channel->publishRaw(bad);
        } else {
          channel->publish(state);
        }
      }
      if (released) {
        const auto g = sim.groundTruth();
        const double tilt = std::acos(std::clamp(1.0 - 2.0 * (g.q(3) * g.q(3) + g.q(4) * g.q(4)), -1.0, 1.0));  // quaternion (x, y, z, w)
        max_tilt = std::max(max_tilt, tilt);
        if (!fell && (g.q(2) < 0.5 || tilt > 0.8)) {
          fell = true;
          t_fall = t;
        }
        if (csv)
          std::fprintf(csv, "%.3f,%.5f,%.5f,%.5f,%.5f,%.3f,%d\n", t, g.q(0), g.q(1), g.q(2), tilt, 1e-6 * static_cast<double>(hw::monotonicNs() - commands.front().ns), damping);
      }
    }
    if (released && t >= duration - 1e-9) break;
    if (!released && hw::monotonicNs() > wait_end) {
      std::printf("no command within %.0f s\n", wait_s);
      return 1;
    }
    next += 1000000;
    const double late = apps::sleepUntil(next);
    if (released) lateness.add(late);
    if (late > 1000.0) ++overruns;
  }
  channel.reset();  // no more callbacks: the samples are ours
  const auto g = sim.groundTruth();
  std::printf("plant result: %s", fell ? "FELL" : "upright");
  if (fell) std::printf(" at %.3f s", t_fall);
  std::printf(" | %.2f s simulated | final position x %.3f y %.3f z %.3f m | largest tilt %.3f rad | %s", sim.time(), g.q(0), g.q(1), g.q(2), max_tilt,
              t_damping >= 0.0 ? "damping received first at " : "no damping received");
  if (t_damping >= 0.0) std::printf("%.3f s", t_damping);
  std::printf("\ncommands received %ld, with a bad checksum %ld | steps that started more than 1 ms late %ld\n", received.load(), bad_checksum.load(), overruns);
  command_interval.print("interval between commands", "ms");
  reaction.print("command after the newest state was sent", "ms");
  lateness.print("plant step lateness", "us");
  if (csv) std::fclose(csv);
  return fell ? 3 : 0;
} catch (const std::exception& e) {
  std::fprintf(stderr, "%s: %s\n", argv[0], e.what());
  return 1;
}
