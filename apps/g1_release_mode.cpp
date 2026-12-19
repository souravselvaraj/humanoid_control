// g1_release_mode: releases the robot's own motion controller (Unitree's motion_switcher ReleaseMode), ONLY after Developer Mode
// has stopped its commands (D-075; for the owner's review; run by the owner, the robot hanging in its support).
//   g1_release_mode [--domain 77]                                   the simulated mode service (g1_dds_plant), loopback
//   ROBOT BUILD ONLY (HC_ROBOT_NETWORK, preset robot; humanoid_hw/launch_gate.hpp):
//   g1_release_mode --hardware --interface IFACE                    THE ROBOT: domain 0 on IFACE
//   g1_release_mode --rehearsal [--domain 77]                       the robot's path, on loopback
// Why: on 2026-12-19, in Developer Mode (switched with the remote), the robot's controller had stopped writing and its motors
// reported mode 0, but its mode service still answered "ai"; every gate refuses then. Unitree's own SDK example for this robot
// calls ReleaseMode until the answer is empty before it starts low-level control.
// What it does, in order (nothing else; it contains no motor-command writer):
//   1. Observes for at least 2 s (humanoid_hw/ownership_monitor.hpp): usable states (900 per s or more, at most 10 ms old, the
//      right revision and ankle mode), NOBODY ELSE WRITING on rt/lowcmd and NO LowCmd ARRIVING (Unitree's controller already
//      stopped commanding: Developer Mode), the mode query answering. Not within 20 s: refused, nothing done.
//   2. If the mode is already released: nothing to do.
//   3. The operator types the shown code, then RELEASE (within 120 s; the conditions must keep holding).
//   4. Up to 5 times: ReleaseMode, 5 s, CheckMode (as Unitree's example); every call and its code printed. Done when CheckMode
//      answers (code 0) with an empty name. If LowCmd messages or another writer appear at any moment: no further release.
// The way back to Unitree's normal controller is not in this program: a reboot (SelectMode's name for the G1 is unknown).
// Exit code: 0 released (or already); 1 refused, nothing sent; 2 stopped because commands or a writer appeared; 3 not released
// after 5 attempts; 130 stopped by the operator.
#include "dds_common.hpp"
#include "humanoid_hw/damping_session.hpp"
#include "humanoid_hw/launch_gate.hpp"
#include "humanoid_hw/low_state_observer.hpp"
#include "humanoid_hw/mode_release.hpp"
#include "humanoid_hw/ownership_monitor.hpp"
#include "humanoid_hw/state_receiver.hpp"
#include "humanoid_model/robot_model.hpp"

#include <unistd.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <iostream>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>

using namespace hc;

namespace {
volatile std::sig_atomic_t signalled = 0;
std::atomic<bool> g_asked{false}, g_confirmed{false};
std::vector<std::string> g_lines;
constexpr int kAttempts = 5;
constexpr double kBetween = 5.0, kSettle = 2.0, kWait = 20.0, kConfirm = 120.0;  // [s]
}  // namespace

int main(int argc, char** argv) try {
  std::string iface = "lo";
  int domain = 77;
  bool hardware = false, rehearsal = false, domain_given = false, iface_given = false;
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
    else throw std::runtime_error("unknown option " + a);
  }
#if !HC_ROBOT_NETWORK
  if (hardware || rehearsal) throw std::runtime_error("this build cannot reach the robot's network (built without HC_ROBOT_NETWORK; preset robot)");
#endif
  if (hardware && rehearsal) throw std::runtime_error("either --hardware or --rehearsal");
  if (hardware && domain_given) throw std::runtime_error("--hardware uses the robot's domain 0: no --domain");
  if (hardware && !iface_given) throw std::runtime_error("--hardware needs --interface IFACE: there is no default");
  if (!hardware && iface_given) throw std::runtime_error("--interface only with --hardware: a simulation uses lo");
  if (!isatty(STDIN_FILENO)) throw std::runtime_error("the confirmation is typed in a terminal: stdin is not one");
  std::optional<hw::RobotNetwork> network;
#if HC_ROBOT_NETWORK
  if (hardware || rehearsal) network.emplace(hw::openRobotNetwork(iface, rehearsal, domain));  // checked before anything joins DDS
#endif
  if (network) domain = network->domain(), iface = network->interface();
  else hw::requireSimulationChannel(domain, iface);

  const model::RobotModel robot(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf");
  hw::OwnershipMonitor::Settings ms;
  ms.domain = domain;
  ms.interface = iface;
  ms.network = network ? &*network : nullptr;
  hw::OwnershipMonitor monitor(robot.jointNames(), robot.limits().q_min, robot.limits().q_max, ms);  // no writer of ours, ever
  hw::ModeRelease release(domain, iface, 2.0, network ? &*network : nullptr);
  std::signal(SIGINT, [](int) { signalled = 1; });
  std::signal(SIGTERM, [](int) { signalled = 1; });
  std::signal(SIGHUP, [](int) { signalled = 1; });
  std::mt19937 rng(static_cast<unsigned>(hw::monotonicNs()));
  const std::string code = std::to_string(1000 + rng() % 9000);
  g_lines = {code, "RELEASE"};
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
  const std::string where = !network ? "loopback, domain " + std::to_string(domain)
                            : network->rehearsal() ? "REHEARSAL on loopback, domain " + std::to_string(domain)
                                                   : "THE ROBOT: interface " + iface + ", domain 0";
  std::printf("# g1_release_mode (%s): releases the robot's motion controller only if its commands have already stopped (Developer Mode)\n", where.c_str());
  std::fflush(stdout);
  const hw::DampingSettings bounds;  // stage 2a's: state age, usable rate
  // The conditions of this program: a usable stream, nobody else writing, nothing arriving, the mode answered.
  auto problem = [&](const hw::DampingInputs& in) -> const char* {
    if (!in.have_state) return "no usable state";
    if (in.state_faults & hw::kStateRejects & ~static_cast<std::uint32_t>(hw::kStateRepeated)) return "the newest message is not usable";
    if (!(static_cast<double>(in.now_ns - in.state_ns) <= 1e9 * bounds.max_state_age_s)) return "the newest usable state is too old";
    if (!(in.usable_rate >= bounds.min_rate)) return "too few usable states per second";
    if (in.foreign_writers < 0) return "not known yet who else writes on rt/lowcmd";
    if (in.foreign_writers > 0) return "somebody writes on rt/lowcmd: the robot's controller still commands (switch to Developer Mode first)";
    if (in.foreign_traffic) return "LowCmd messages arrive: the robot's controller still commands (switch to Developer Mode first)";
    if (in.mode_released < 0) return "the robot's motion controller: no answer";
    return nullptr;
  };
  hw::DampingInputs in;
  const std::int64_t start = hw::monotonicNs();
  std::int64_t ok_since = -1, asked_ns = -1;
  while (true) {  // steps 1 to 3
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    monitor.observe(in);
    in.now_ns = hw::monotonicNs();
    if (signalled) {
      std::printf("stopped by the operator: nothing was released\n");
      return 130;
    }
    const char* bad = problem(in);
    if (asked_ns < 0) {
      if (bad != nullptr) {
        ok_since = -1;
        if (1e-9 * static_cast<double>(in.now_ns - start) > kWait) {
          std::printf("refused: %s | other writers: %s | the motion controller: %s | nothing was released\n", bad, monitor.writersReport().c_str(), monitor.modeReport().c_str());
          return 1;
        }
        continue;
      }
      if (ok_since < 0) ok_since = in.now_ns;
      if (1e-9 * static_cast<double>(in.now_ns - ok_since) < kSettle) continue;
      if (in.mode_released == 1) {
        std::printf("nothing to do: the motion controller is already released (%s)\n", monitor.modeReport().c_str());
        return 0;
      }
      asked_ns = in.now_ns;
      g_asked = true;
      std::printf("\nREADY TO RELEASE: no other writer, no LowCmd arriving, states %.0f per s; the motion controller: %s.\n"
                  "The robot hanging in its support, emergency stop in hand? Type %s and Enter, then RELEASE and Enter (Ctrl-C stops).\n",
                  in.usable_rate, monitor.modeReport().c_str(), code.c_str());
      std::fflush(stdout);
      continue;
    }
    if (bad != nullptr) {
      std::printf("refused: %s after READY: nothing was released\n", bad);
      return 1;
    }
    if (g_confirmed.load()) break;
    if (1e-9 * static_cast<double>(in.now_ns - asked_ns) > kConfirm) {
      std::printf("refused: no confirmation within %.0f s: nothing was released\n", kConfirm);
      return 1;
    }
  }
  // Step 4: the release, as Unitree's example does it; watched for commands appearing all along.
  const long messages_before = monitor.foreignMessages();
  for (int attempt = 1; attempt <= kAttempts; ++attempt) {
    const std::int32_t r = release.release();
    std::printf("ReleaseMode, attempt %d: code %d\n", attempt, r);
    std::fflush(stdout);
    for (int k = 0; k < static_cast<int>(kBetween * 100); ++k) {  // 5 s, checked every 10 ms
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      monitor.observe(in);
      if (signalled) {
        std::printf("stopped by the operator after %d release call(s); the motion controller: %s\n", attempt, monitor.modeReport().c_str());
        return 130;
      }
      if (in.foreign_writers > 0 || monitor.foreignMessages() > messages_before) {
        std::printf("STOPPED: %s appeared after the release call; no further release | other writers: %s\n", in.foreign_writers > 0 ? "a writer on rt/lowcmd" : "LowCmd messages",
                    monitor.writersReport().c_str());
        return 2;
      }
    }
    const hw::ModeAnswer a = release.check();
    std::printf("CheckMode after attempt %d: code %d, name \"%s\", form \"%s\"\n", attempt, a.code, a.name.c_str(), a.form.c_str());
    std::fflush(stdout);
    if (a.code == 0 && a.name.empty()) {
      std::printf("RELEASED: the motion controller reports no mode. Next: scripts/dry_run_session.sh (should be READY). Back to normal: reboot.\n");
      return 0;
    }
  }
  std::printf("NOT RELEASED after %d attempts: the motion controller still reports \"%s\" (a question for Unitree)\n", kAttempts, release.check().name.c_str());
  return 3;
} catch (const std::exception& e) {
  std::fprintf(stderr, "%s: %s\n", argv[0], e.what());
  return 1;
}
