// g1_hw_observe: read-only look at a G1's rt/lowstate (M12, PLAN §13 step 4). It links no motor-command code.
//   g1_hw_observe --interface IFACE [--domain 0] [--seconds 10] [--raw FILE] [--csv FILE] [--mode-machine 4]
//   g1_hw_observe --interface IFACE --guide [--guide-seconds 6] [--raw FILE]     joint by joint, moved by hand (JointGuide);
//                 the operator starts each joint with Enter and can repeat it. --guide-auto: no prompts, one window after the
//                 other (rehearsal with g1_dds_plant --show-joints)
//   g1_hw_observe --replay FILE [--csv FILE]                                     the same report from a raw recording
// --raw keeps every message as received (receive time and all 2092 bytes), so that later questions need no second session.
// Reports what must be known before anything else is attempted: robot revision and ankle mode, checksum validity, tick rate
// and gaps, who publishes states and who could command the motors (DDS discovery), joint map plausibility (every joint inside the model's range), orientation, motor fault codes, temperatures.
// Subscribing sends no motor command, but DDS discovery does announce this computer on the named network.
#include "dds_common.hpp"
#include "humanoid_common/triple_buffer.hpp"
#include "humanoid_hw/joint_guide.hpp"
#include "humanoid_hw/low_state_observer.hpp"
#include "humanoid_hw/publisher_watch.hpp"
#include "humanoid_hw/state_receiver.hpp"
#include "humanoid_model/robot_model.hpp"

#include <cstdio>
#include <exception>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

using namespace hc;

namespace {
// What makes the joints of a message untrustworthy. Not a repeated tick: the robot sends about 1050 messages per s on a tick
// of 1 ms, so every twentieth shares its tick with the one before (measured 2026-12-16).
constexpr std::uint32_t kDistrust = hc::hw::kStateRejects & ~static_cast<std::uint32_t>(hc::hw::kStateRepeated);
constexpr char kRawMagic[8] = {'H', 'C', 'L', 'O', 'W', 'S', 'T', '1'};  // then: int64 receive time [ns], LowStateImage (2092 bytes), ...

// Hands messages from the receive thread to a writing thread. add() copies into memory under a lock that is only ever held for
// a copy or a swap, never for a write.
class Recorder {
 public:
  struct Item {
    std::int64_t t;
    hc::hw::LowStateImage image;
    std::uint32_t faults;
  };
  explicit Recorder(std::function<void(const Item&)> write) : write_(std::move(write)) {
    incoming_.reserve(4096);
    writing_.reserve(4096);
    thread_ = std::thread([this] {
      bool last = false;
      while (!last) {
        last = done_.load(std::memory_order_acquire);
        {
          const std::lock_guard<std::mutex> lock(mutex_);
          incoming_.swap(writing_);
        }
        for (const Item& x : writing_) write_(x);
        writing_.clear();
        if (!last) std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    });
  }
  ~Recorder() {
    done_.store(true, std::memory_order_release);
    thread_.join();
  }
  void add(std::int64_t t, const hc::hw::LowStateImage& m, std::uint32_t faults) {
    const std::lock_guard<std::mutex> lock(mutex_);
    incoming_.push_back({t, m, faults});
  }

 private:
  std::function<void(const Item&)> write_;
  std::mutex mutex_;
  std::vector<Item> incoming_, writing_;
  std::atomic<bool> done_{false};
  std::thread thread_;
};
}

int main(int argc, char** argv) try {
  std::string interface, csv_path, raw_path, replay_path;
  bool guide = false, guide_auto = false;
  double guide_seconds = 6.0;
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
    else if (a == "--raw") raw_path = next();
    else if (a == "--replay") replay_path = next();
    else if (a == "--guide") guide = true;
    else if (a == "--guide-auto") guide = guide_auto = true;
    else if (a == "--guide-seconds") guide_seconds = std::stod(next());
    else if (a == "--mode-machine") mode_machine = std::stoi(next());
    else {
      std::fprintf(stderr, "usage: g1_hw_observe --interface IFACE [--domain 0] [--seconds 10] [--guide | --guide-auto] [--raw FILE] [--csv FILE] [--mode-machine 4]\n       g1_hw_observe --replay FILE [--csv FILE]\n");
      return 2;
    }
  }
  const auto& instructions = hw::jointInstructions();
  if (guide) seconds = 3.0 + guide_seconds * static_cast<double>(instructions.size());
  if (interface.empty() && replay_path.empty()) {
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
  std::FILE* raw = raw_path.empty() ? nullptr : std::fopen(raw_path.c_str(), "wbx");  // never overwrites a recording
  if (!raw_path.empty() && !raw) throw std::runtime_error("cannot create " + raw_path + " (it must not exist yet)");
  if (raw) std::fwrite(kRawMagic, 1, sizeof kRawMagic, raw);
  const auto capacity = static_cast<std::size_t>(1100.0 * std::max(seconds, replay_path.empty() ? 0.0 : 3600.0)) + 100;
  apps::Samples interval_ms(capacity), latency_us(capacity);
  std::unique_ptr<hw::PublisherWatch> watch = replay_path.empty() ? std::make_unique<hw::PublisherWatch>(domain, interface) : nullptr;
  std::int64_t last_ns = 0;
  long seen = 0;
  // Files are written by a thread of their own: a write can block for 10 ms and more, and in the receive thread that loses
  // messages (measured 2026-12-16: gaps of 11 to 13 ms in the first recordings of the robot, none without recording).
  auto write = [&](const Recorder::Item& item) {
    const std::int64_t t = item.t;
    const hw::LowStateImage& m = item.image;
    const std::uint32_t f = item.faults;
    if (raw) {
      std::fwrite(&t, sizeof t, 1, raw);
      std::fwrite(&m, sizeof m, 1, raw);
    }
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
  };
  std::unique_ptr<Recorder> recorder = raw || csv ? std::make_unique<Recorder>(write) : nullptr;
  // One message, live or replayed; live: on the SDK's receive thread, the only writer of everything above.
  auto take = [&](const hw::LowStateImage& m, std::int64_t t) {
      const std::uint32_t f = receiver.receive(m, t, obs);
      if (last_ns != 0) interval_ms.add(1e-6 * static_cast<double>(t - last_ns));
      last_ns = t;
      std::int64_t sent = 0;
      if (apps::readStamp(m.reserve, sent)) latency_us.add(1e-3 * static_cast<double>(t - sent));
      if (recorder) recorder->add(t, m, f);
      latest.back() = {m, obs, f, receiver.timing(), receiver.faultCounts()};
      latest.publish();
  };
  std::vector<std::string> guide_lines;
  bool guide_ok = true;
  std::size_t good_joints = 0;
  if (!replay_path.empty()) {
    std::FILE* f = std::fopen(replay_path.c_str(), "rb");
    char magic[sizeof kRawMagic];
    if (!f || std::fread(magic, 1, sizeof magic, f) != sizeof magic || std::memcmp(magic, kRawMagic, sizeof magic) != 0) throw std::runtime_error(replay_path + " is not a recording of this program");
    std::int64_t t = 0;
    hw::LowStateImage m;
    while (std::fread(&t, sizeof t, 1, f) == 1 && std::fread(&m, sizeof m, 1, f) == 1) take(m, t), ++seen;
    std::fclose(f);
    std::printf("replayed %ld messages from %s\n", seen, replay_path.c_str());
  } else {
    hw::LowStateObserver observer(domain, interface, take);
    const std::int64_t t0 = hw::monotonicNs();
    if (guide) {
      apps::sleepUntil(t0 + (guide_auto ? 3000000000 : 1000000000));
      // Not on a stream whose joints cannot be trusted: another robot, another ankle mode, a checksum that does not fit.
      const bool any = latest.update();
      if (!any || (latest.front().faults & kDistrust) != 0) {
        std::printf("\nSTOP, no joint test: %s\n", any ? hw::describeStateFaults(latest.front().faults).c_str() : "no message on rt/lowstate");
        guide_ok = false;
      }
      if (guide_ok) std::printf("Motors without torque, robot supported. Move the named joint once in the direction named, then back, within %.0f s.\n", guide_seconds);
      // Joints from the message itself, by slot; a window counts only with usable states in it.
      const std::vector<int>& slots = receiver.slots();
      Eigen::VectorXd q(robot.kNj), dq(robot.kNj);
      auto joints = [&] {
        for (std::size_t j = 0; j < slots.size(); ++j) {
          const auto& m = latest.front().image.motor[static_cast<std::size_t>(slots[j])];
          q(static_cast<Eigen::Index>(j)) = static_cast<double>(m.q);
          dq(static_cast<Eigen::Index>(j)) = static_cast<double>(m.dq);
        }
      };
      auto answer = [&]() -> std::string {  // a line from the operator; "q" at the end of the input
        std::fflush(stdout);
        char line[64];
        if (std::fgets(line, sizeof line, stdin) == nullptr) return "q";
        return std::string(line, std::strcspn(line, "\r\n"));
      };
      bool go_on = guide_ok;
      for (std::size_t j = 0; j < instructions.size() && go_on;) {
        const std::string name = instructions[j].joint;
        const int expected = static_cast<int>(std::find(robot.jointNames().begin(), robot.jointNames().end(), name) - robot.jointNames().begin());
        std::printf("%2zu/%zu  %-27s %s ... ", j + 1, instructions.size(), name.c_str(), instructions[j].positive);
        if (!guide_auto) {
          std::printf("[Enter: start, q: end] ");
          if (answer() == "q") break;
          std::printf("      now ... ");
        }
        std::fflush(stdout);
        hw::JointGuide g;
        long usable = 0;
        const std::int64_t end = hw::monotonicNs() + static_cast<std::int64_t>(1e9 * guide_seconds);
        latest.update();  // whatever came before this window
        while (hw::monotonicNs() < end) {
          apps::sleepUntil(hw::monotonicNs() + 5000000);
          if (!latest.update() || (latest.front().faults & kDistrust) != 0) continue;
          joints();
          if (usable++ == 0) g.start(q);
          g.sample(q, dq);
          ++seen;
        }
        char line[256];
        bool good = false;
        if (usable < 20) {
          std::snprintf(line, sizeof line, "NO USABLE STATES (%s)", hw::describeStateFaults(latest.front().faults).c_str());
        } else {
          const hw::JointGuide::Result x = g.finish(expected);
          good = x.verdict == hw::JointGuide::Verdict::Correct && x.velocity_agrees > 0.8;
          static const char* const words[] = {"OK", "WRONG SIGN", "ANOTHER JOINT", "NO MOTION"};
          std::snprintf(line, sizeof line, "%s%s%s %+.3f rad, next joint %.3f rad, velocity sign agrees %.0f %%", words[static_cast<int>(x.verdict)], x.moved >= 0 ? ": " : "",
                        x.moved >= 0 ? robot.jointNames()[static_cast<std::size_t>(x.moved)].c_str() : "", x.excursion, x.second, 100.0 * x.velocity_agrees);
        }
        std::printf("%s\n", line);
        if (!good && !guide_auto) {
          std::printf("       [Enter: repeat this joint, n: keep this result and go on, q: end] ");
          const std::string a = answer();
          if (a == "q") go_on = false;
          else if (a != "n") continue;
        }
        guide_lines.push_back(name + ": " + line);
        good_joints += good;
        ++j;
      }
      guide_ok = guide_ok && good_joints == instructions.size();
    } else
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
  recorder.reset();  // writes what is left
  if (csv) std::fclose(csv);
  if (raw) std::fclose(raw);
  const auto commanders = watch ? watch->publishers("rt/lowcmd") : std::vector<hw::Publisher>{}, reporters = watch ? watch->publishers("rt/lowstate") : std::vector<hw::Publisher>{};
  if (watch) std::printf("\npublishers on rt/lowstate: %zu, on rt/lowcmd: %zu%s\n", reporters.size(), commanders.size(), commanders.empty() ? "" : "  <- somebody can command the motors now");
  for (const auto* list : {&reporters, &commanders})
    for (const hw::Publisher& p : *list)
      std::printf("  %s: %s, participant %s, type %s\n", list == &commanders ? "rt/lowcmd " : "rt/lowstate", p.process.empty() ? "unnamed process" : p.process.c_str(), p.participant.c_str(),
                  p.type.c_str());
  if (seen == 0) return 1;
  if (guide) std::printf("\njoints: %s\n", guide_ok ? "all 23 react with the model's name and sign" : "NOT confirmed");
  if (guide && !guide_ok) {
    std::printf("confirmed %zu of %zu; the others:\n", good_joints, instructions.size());
    for (const std::string& l : guide_lines)
      if (l.find(": OK") == std::string::npos) std::printf("  %s\n", l.c_str());
  }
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
  return r.timing.used > 0 && guide_ok ? 0 : 1;
} catch (const std::exception& e) {
  std::fprintf(stderr, "%s: %s\n", argv[0], e.what());
  return 1;
}
