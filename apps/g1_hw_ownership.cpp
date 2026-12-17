// g1_hw_ownership: who controls the robot's motors? A diagnostic (D-073). Listens, and with --query-mode asks the robot's
// motion_switcher service which motion controller is active (CheckMode only; the code cannot release or select one).
//   g1_hw_ownership --interface IFACE [--domain 0] [--seconds 5] [--query-mode] [--record-lowcmd FILE]
// --record-lowcmd: every LowCmd message that arrives, with its receive time (header "HCLOWCMD1", then int64 ns and the message
// image, 1004 bytes each): what the robot's own controller commands, read without sending anything.
// Listening (LowState, the writers on rt/lowcmd, the LowCmd messages that arrive) is read-only and works on any interface, like
// g1_hw_observe. The mode query transmits a request: like every transmitting part it is limited to the loopback interface until
// its use on the robot has been reviewed and authorized (docs/HARDWARE_COMMISSIONING.md).
// Prerequisites of exclusive low-level control, each PASS, FAIL or UNKNOWN (unknown never counts as satisfied):
//   states of the expected revision and ankle mode, usable, about 1000 per second, without a motor fault code;
//   nobody writing on rt/lowcmd; no LowCmd message arriving; the motion controller released (needs --query-mode).
// A released controller does not by itself mean that nobody else commands the motors: all three are required.
// Exit code: 0 satisfied; 1 not satisfied; 2 unknown.
#include "humanoid_hw/low_cmd_channel.hpp"
#include "humanoid_hw/low_state_observer.hpp"
#include "humanoid_hw/ownership_dds.hpp"
#include "humanoid_hw/publisher_watch.hpp"
#include "humanoid_hw/state_receiver.hpp"
#include "humanoid_model/robot_model.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace hc;

int main(int argc, char** argv) try {
  std::string iface;
  int domain = 0;
  double seconds = 5.0;
  bool query_mode = false;
  std::string record_path;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (++i >= argc) throw std::runtime_error(a + " needs a value");
      return argv[i];
    };
    if (a == "--interface") iface = next();
    else if (a == "--domain") domain = std::stoi(next());
    else if (a == "--seconds") seconds = std::stod(next());
    else if (a == "--query-mode") query_mode = true;
    else if (a == "--record-lowcmd") record_path = next();
    else throw std::runtime_error("unknown option " + a);
  }
  if (iface.empty()) throw std::runtime_error("--interface IFACE is required");
  if (query_mode) hw::requireSimulationChannel(domain, iface);  // the query transmits: loopback only for now
  const model::RobotModel robot(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf");
  hw::StateReceiver receiver(robot.jointNames(), robot.limits().q_min, robot.limits().q_max);
  std::mutex mutex;
  long messages = 0, usable = 0;
  std::uint32_t seen_faults = 0;
  std::set<int> revisions, ankle_modes;
  std::array<std::uint32_t, 2> version{};
  common::RobotObservation obs;
  obs.joints.resize(robot.kNj);
  hw::LowStateObserver observer(domain, iface, [&](const hw::LowStateImage& m, std::int64_t t) {
    const std::lock_guard<std::mutex> lock(mutex);
    ++messages;
    const std::uint32_t f = receiver.receive(m, t, obs);
    seen_faults |= f & ~static_cast<std::uint32_t>(hw::kStateRepeated);  // a repeated tick is normal for this robot (D-071)
    usable += !(f & hw::kStateRejects);
    revisions.insert(m.mode_machine);
    ankle_modes.insert(m.mode_pr);
    version = m.version;
  });
  hw::PublisherWatch watch(domain, iface);
  struct Cmd {
    std::int64_t ns;
    hw::LowCmdImage image;
  };
  std::vector<Cmd> commands;
  if (!record_path.empty()) commands.reserve(static_cast<std::size_t>(2100.0 * seconds) + 1000);
  std::mutex cmd_mutex;
  hw::LowCmdListener listener(domain, iface, [&](const hw::LowCmdImage& c, std::int64_t t) {
    const std::lock_guard<std::mutex> lock(cmd_mutex);
    if (commands.size() < commands.capacity()) commands.push_back({t, c});
  });
  std::unique_ptr<hw::ModeQuery> query = query_mode ? std::make_unique<hw::ModeQuery>(domain, iface, 2.0) : nullptr;
  int max_writers = -1;
  std::vector<hw::Publisher> writers;
  const auto t0 = std::chrono::steady_clock::now();
  while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < seconds) {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    std::vector<hw::Publisher> w = watch.publishers("rt/lowcmd");
    int n = 0;
    for (const auto& p : w) n += !p.own;
    if (n >= max_writers) max_writers = n, writers = w;
  }
  hw::ModeAnswer mode;
  if (query) mode = query->check();
  const long lowcmd = listener.received();
  if (!record_path.empty()) {
    const std::lock_guard<std::mutex> lock(cmd_mutex);
    std::FILE* f = std::fopen(record_path.c_str(), "wb");
    if (!f) throw std::runtime_error("cannot write " + record_path);
    std::fwrite("HCLOWCMD1", 1, 9, f);
    for (const Cmd& c : commands) {
      std::fwrite(&c.ns, sizeof c.ns, 1, f);
      std::fwrite(&c.image, sizeof c.image, 1, f);
    }
    std::fclose(f);
    std::printf("LowCmd messages recorded: %zu in %s\n", commands.size(), record_path.c_str());
  }
  std::lock_guard<std::mutex> lock(mutex);
  const double rate = static_cast<double>(usable) / seconds;
  auto word = [](int v) { return v > 0 ? "PASS" : v == 0 ? "FAIL" : "UNKNOWN"; };
  const int states_ok = messages == 0 ? -1 : (revisions == std::set<int>{hw::kModeMachine23DofRev10} && ankle_modes == std::set<int>{0} && rate >= 900.0 &&
                                               !(seen_faults & (hw::kStateRejects | hw::kStateMotorFault | hw::kStateUnusedSlot)));
  const int writers_ok = max_writers < 0 ? -1 : max_writers == 0;
  const int traffic_ok = lowcmd == 0;
  const int mode_ok = !query ? -1 : mode.released();
  std::printf("robot: %ld messages in %.1f s (%.0f usable per s) | mode_machine", messages, seconds, rate);
  for (int r : revisions) std::printf(" %d", r);
  std::printf(" (expected %d) | mode_pr", hw::kModeMachine23DofRev10);
  for (int r : ankle_modes) std::printf(" %d", r);
  std::printf(" | version field %u.%u (the firmware's version string is not in LowState: Unitree's app shows it) | faults seen: %s\n", version[0], version[1],
              hw::describeStateFaults(seen_faults).c_str());
  std::printf("writers on rt/lowcmd other than this program, at most: %d\n", max_writers);
  for (const auto& p : writers)
    if (!p.own) std::printf("  %s, participant %s, type %s\n", p.process.empty() ? "an unnamed process" : p.process.c_str(), p.participant.c_str(), p.type.c_str());
  std::printf("LowCmd messages that arrived: %ld\n", lowcmd);
  if (query) std::printf("motion controller: %s (form \"%s\", name \"%s\", code %d)\n", mode.code != 0 ? "no answer" : mode.name.empty() ? "released" : "ACTIVE", mode.form.c_str(),
                         mode.name.c_str(), mode.code);
  else std::printf("motion controller: not asked (--query-mode; loopback only until authorized)\n");
  std::printf("prerequisites of exclusive low-level control: states %s | nobody else writing %s | no LowCmd traffic %s | controller released %s\n", word(states_ok),
              word(writers_ok), word(traffic_ok), word(mode_ok));
  const bool any_fail = states_ok == 0 || writers_ok == 0 || traffic_ok == 0 || mode_ok == 0;
  const bool any_unknown = states_ok < 0 || writers_ok < 0 || mode_ok < 0;
  std::printf("=> %s\n", any_fail ? "NOT SATISFIED" : any_unknown ? "UNKNOWN (counts as not satisfied)" : "SATISFIED");
  return any_fail ? 1 : any_unknown ? 2 : 0;
} catch (const std::exception& e) {
  std::fprintf(stderr, "%s: %s\n", argv[0], e.what());
  return 1;
}
