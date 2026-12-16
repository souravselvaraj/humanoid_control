// g1_hw_observe: read-only look at a G1's rt/lowstate (M12, PLAN §13 step 4). It links no motor-command code.
//   g1_hw_observe --interface IFACE [--domain 0] [--seconds 10] [--csv FILE] [--mode-machine 4]
// Reports what must be known before anything else is attempted: robot revision and ankle mode, checksum validity, tick rate
// and gaps, who publishes states and who could command the motors (DDS discovery), joint map plausibility (every joint inside the model's range), orientation, motor fault codes, temperatures.
// Subscribing sends no motor command, but DDS discovery does announce this computer on the named network.
#include "dds_common.hpp"
#include "humanoid_common/triple_buffer.hpp"
#include "humanoid_hw/low_state_observer.hpp"
#include "humanoid_hw/publisher_watch.hpp"
#include "humanoid_hw/state_receiver.hpp"
#include "humanoid_model/robot_model.hpp"

#include <cstdio>
#include <exception>
#include <cstring>
#include <stdexcept>
#include <string>

using namespace hc;

int main(int argc, char** argv) try {
  std::string interface, csv_path;
  int domain = 0, mode_machine = hw::kModeMachine23DofRev10;
  double seconds = 10.0;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (++i >= argc) throw std::runtime_error(a + " needs a value");
      return argv[i];
    };
    if (a == "--interface") interface = next();
    else if (a == "--domain") domain = std::stoi(next());
    else if (a == "--seconds") seconds = std::stod(next());
    else if (a == "--csv") csv_path = next();
    else if (a == "--mode-machine") mode_machine = std::stoi(next());
    else {
      std::fprintf(stderr, "usage: g1_hw_observe --interface IFACE [--domain 0] [--seconds 10] [--csv FILE] [--mode-machine 4]\n");
      return 2;
    }
  }
  if (interface.empty()) {
    std::fprintf(stderr, "name the network interface: --interface IFACE\n");
    return 2;
  }
  const model::RobotModel robot(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  hw::StateReceiverSettings settings;
  settings.mode_machine = static_cast<std::uint8_t>(mode_machine);
  hw::StateReceiver receiver(robot.jointNames(), robot.limits().q_min, robot.limits().q_max, settings);

  struct Received {
    hw::LowStateImage image;
    common::RobotObservation obs;
    std::uint32_t faults = 0;
    hw::StreamTiming timing;
    std::array<long, 16> counts{};
  };
  common::TripleBuffer<Received> latest;
  common::RobotObservation obs;
  std::FILE* csv = csv_path.empty() ? nullptr : std::fopen(csv_path.c_str(), "w");
  if (!csv_path.empty() && !csv) throw std::runtime_error("cannot write " + csv_path);
  if (csv) {
    std::fprintf(csv, "receive_ns,tick,faults,qw,qx,qy,qz,gx,gy,gz,ax,ay,az");
    for (const auto& j : robot.jointNames()) std::fprintf(csv, ",q_%s,dq_%s,tau_%s", j.c_str(), j.c_str(), j.c_str());
    std::fprintf(csv, "\n");
  }
  const auto capacity = static_cast<std::size_t>(1100.0 * seconds) + 100;
  apps::Samples interval_ms(capacity), latency_us(capacity);
  hw::PublisherWatch watch(domain, interface);
  std::int64_t last_ns = 0;
  long seen = 0;
  {
    hw::LowStateObserver observer(domain, interface, [&](const hw::LowStateImage& m, std::int64_t t) {  // the only writer of everything above
      const std::uint32_t f = receiver.receive(m, t, obs);
      if (last_ns != 0) interval_ms.add(1e-6 * static_cast<double>(t - last_ns));
      last_ns = t;
      std::int64_t sent = 0;
      if (apps::readStamp(m.reserve, sent)) latency_us.add(1e-3 * static_cast<double>(t - sent));
      if (csv) {
        std::fprintf(csv, "%lld,%u,%u", static_cast<long long>(t), m.tick, f);
        for (float x : m.imu.quaternion) std::fprintf(csv, ",%.9g", static_cast<double>(x));
        for (float x : m.imu.gyroscope) std::fprintf(csv, ",%.9g", static_cast<double>(x));
        for (float x : m.imu.accelerometer) std::fprintf(csv, ",%.9g", static_cast<double>(x));
        for (int s : receiver.slots()) {
          const auto& j = m.motor[static_cast<std::size_t>(s)];
          std::fprintf(csv, ",%.9g,%.9g,%.9g", static_cast<double>(j.q), static_cast<double>(j.dq), static_cast<double>(j.tau_est));
        }
        std::fprintf(csv, "\n");
      }
      latest.back() = {m, obs, f, receiver.timing(), receiver.faultCounts()};
      latest.publish();
    });
    const std::int64_t t0 = hw::monotonicNs();
    for (int s = 1; s <= static_cast<int>(std::ceil(seconds)); ++s) {
      apps::sleepUntil(t0 + static_cast<std::int64_t>(std::min(seconds, static_cast<double>(s)) * 1e9));
      if (!latest.update()) {
        std::printf("%3d s: no message on rt/lowstate (interface %s, domain %d)\n", s, interface.c_str(), domain);
        continue;
      }
      const Received& r = latest.front();
      ++seen;
      std::printf("%3d s: %ld messages, %.1f per s, tick %u (%.1f per s), longest gap %.2f ms, rejected %ld | faults now: %s\n", s, r.timing.received,
                  r.timing.mean_interval_ms > 0 ? 1e3 / r.timing.mean_interval_ms : 0.0, r.image.tick, r.timing.ticks_per_second, r.timing.max_interval_ms,
                  r.timing.rejected, hw::describeStateFaults(r.faults).c_str());
    }
  }  // the subscription ends here: the callback no longer runs
  latest.update();
  if (csv) std::fclose(csv);
  const auto commanders = watch.publishers("rt/lowcmd"), reporters = watch.publishers("rt/lowstate");
  std::printf("\npublishers on rt/lowstate: %zu, on rt/lowcmd: %zu%s\n", reporters.size(), commanders.size(), commanders.empty() ? "" : "  <- somebody can command the motors now");
  for (const auto* list : {&reporters, &commanders})
    for (const hw::Publisher& p : *list)
      std::printf("  %s: %s, participant %s, type %s\n", list == &commanders ? "rt/lowcmd " : "rt/lowstate", p.process.empty() ? "unnamed process" : p.process.c_str(), p.participant.c_str(),
                  p.type.c_str());
  if (seen == 0) return 1;
  const Received& r = latest.front();
  std::printf("\nfirmware version field: %u.%u | mode_machine %u (expected %d) | mode_pr %u (0: PR, serial ankles)\n", r.image.version[0], r.image.version[1],
              r.image.mode_machine, mode_machine, r.image.mode_pr);
  interval_ms.print("interval between messages", "ms");
  if (latency_us.size() > 0) latency_us.print("one-way latency from a SIMULATED robot on this computer", "us");
  else std::printf("one-way latency: not observable (no common clock with the sender)\n");
  std::printf("orientation (w, x, y, z): %.4f %.4f %.4f %.4f | gyro %.4f %.4f %.4f rad/s | accelerometer %.3f %.3f %.3f m/s^2 (upright at rest: 0 0 +9.81)\n",
              static_cast<double>(r.image.imu.quaternion[0]), static_cast<double>(r.image.imu.quaternion[1]), static_cast<double>(r.image.imu.quaternion[2]),
              static_cast<double>(r.image.imu.quaternion[3]), static_cast<double>(r.image.imu.gyroscope[0]), static_cast<double>(r.image.imu.gyroscope[1]),
              static_cast<double>(r.image.imu.gyroscope[2]), static_cast<double>(r.image.imu.accelerometer[0]), static_cast<double>(r.image.imu.accelerometer[1]),
              static_cast<double>(r.image.imu.accelerometer[2]));
  std::printf("%-28s %4s %9s %9s %9s %18s %6s %6s\n", "joint", "slot", "q [rad]", "dq", "tau_est", "range [rad]", "T [C]", "fault");
  for (std::size_t j = 0; j < receiver.slots().size(); ++j) {
    const auto& m = r.image.motor[static_cast<std::size_t>(receiver.slots()[j])];
    const auto i = static_cast<Eigen::Index>(j);
    std::printf("%-28s %4d %9.4f %9.4f %9.3f   [%6.2f, %6.2f] %3d/%-3d %5u\n", robot.jointNames()[j].c_str(), receiver.slots()[j], static_cast<double>(m.q),
                static_cast<double>(m.dq), static_cast<double>(m.tau_est), robot.limits().q_min(i), robot.limits().q_max(i), m.temperature[0], m.temperature[1],
                m.motorstate);
  }
  for (std::uint32_t b = 0; b < 16; ++b)
    if (r.counts[b] > 0) std::printf("fault \"%s\": %ld messages\n", hw::describeStateFaults(1u << b).c_str(), r.counts[b]);
  return r.timing.used > 0 ? 0 : 1;
} catch (const std::exception& e) {
  std::fprintf(stderr, "%s: %s\n", argv[0], e.what());
  return 1;
}
