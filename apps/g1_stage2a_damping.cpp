// g1_stage2a_damping: stage 2a of commissioning, damping only (docs/HARDWARE_COMMISSIONING.md, D-073, D-074).
//   g1_stage2a_damping --config stage2a_damping.conf [--domain 77] [--log PREFIX] [--dry-run]     the simulated robot, loopback
//   ROBOT BUILD ONLY (HC_ROBOT_NETWORK, preset robot; launch_gate.hpp):
//   g1_stage2a_damping --config F --hardware --interface IFACE [--log PREFIX] [--dry-run]       THE ROBOT: domain 0 on IFACE
//   g1_stage2a_damping --config F --rehearsal [--domain 77] [--log PREFIX] [--dry-run]          the robot's path, on loopback
// Independent of the locomotion controller: no MPC, no WBC, no estimator, no simulator. Sends one command, pure damping (kp 0,
// tau 0, dq 0, kd per joint from the configuration, at most 3), every 2 ms, and only between the operator's confirmation and the
// end. The safe state is silence (humanoid_hw/damping_session.hpp has the state table). The operator confirms by typing a
// code shown on the terminal (with --hardware or --rehearsal, then also DAMPING ONLY); there is no option that skips it, and
// stdin must be a terminal. The command writer is created only at that confirmation; on the robot's network from a RobotLink
// granted on the observations of that moment. --dry-run: every check up to READY, then the end; no writer is ever created.
// --hardware: IFACE must be up with an address in 192.168.123.0/24, checked before anything joins DDS. Only for stage 2a as
// written in docs/HARDWARE_COMMISSIONING.md: the robot fully supported, feet free, its own controller released by its operator.
// Exit code: 0 the duration was reached (dry run: ready); 1 refused, nothing sent; 2 aborted; 130 stopped by a signal.
#include "dds_common.hpp"
#include "humanoid_common/triple_buffer.hpp"
#include "humanoid_hw/damping_session.hpp"
#include "humanoid_hw/launch_gate.hpp"
#include "humanoid_hw/low_cmd_channel.hpp"
#include "humanoid_hw/low_state_observer.hpp"  // monotonicNs
#include "humanoid_hw/ownership_dds.hpp"
#include "humanoid_hw/ownership_monitor.hpp"
#include "humanoid_hw/state_receiver.hpp"
#include "humanoid_model/robot_model.hpp"

#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <csignal>
#include <cstdio>
#include <cstring>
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
// Read by the thread that waits for the operator's line; it is never joined (blocked in getline), so its state outlives main.
std::atomic<bool> g_run{true}, g_confirmed{false}, g_asked{false};
std::string g_code;
std::vector<std::string> g_lines;  // what the operator types, in order (written before the reader starts)
}  // namespace

int main(int argc, char** argv) try {
  std::string config, log_prefix, iface = "lo";
  int domain = 77;
  bool hardware = false, rehearsal = false, dry_run = false, domain_given = false, iface_given = false;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (++i >= argc) throw std::runtime_error(a + " needs a value");
      return argv[i];
    };
    if (a == "--config") config = next();
    else if (a == "--domain") domain = std::stoi(next()), domain_given = true;
    else if (a == "--log") log_prefix = next();
    else if (a == "--hardware") hardware = true;
    else if (a == "--rehearsal") rehearsal = true;
    else if (a == "--interface") iface = next(), iface_given = true;
    else if (a == "--dry-run") dry_run = true;
    else throw std::runtime_error("unknown option " + a);
  }
  if (config.empty()) throw std::runtime_error("--config FILE is required");
#if !HC_ROBOT_NETWORK
  if (hardware || rehearsal) throw std::runtime_error("this build cannot reach the robot's network (built without HC_ROBOT_NETWORK; preset robot)");
#endif
  if (hardware && rehearsal) throw std::runtime_error("either --hardware or --rehearsal");
  if (hardware && domain_given) throw std::runtime_error("--hardware uses the robot's domain 0: no --domain");
  if (hardware && !iface_given) throw std::runtime_error("--hardware needs --interface IFACE: there is no default");
  if (!hardware && iface_given) throw std::runtime_error("--interface only with --hardware: a simulation uses lo");
  if (!dry_run && !isatty(STDIN_FILENO)) throw std::runtime_error("the confirmation is typed in a terminal: stdin is not one");
  // The network, checked before anything joins DDS.
  std::optional<hw::RobotNetwork> network;
#if HC_ROBOT_NETWORK
  if (hardware || rehearsal) network.emplace(hw::openRobotNetwork(iface, rehearsal, domain));
#endif
  if (network) domain = network->domain(), iface = network->interface();
  else hw::requireSimulationChannel(domain, iface);

  const model::RobotModel robot(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf");
  const hw::DampingSettings settings = hw::loadDampingSettings(config, robot.jointNames());
  hw::DampingSession session(settings);
  const hw::LowCmdImage damping = hw::dampingImage(settings);
  if (hw::dampingFaults(damping, settings) != 0) throw std::logic_error("the damping command fails its own check");

  // Observation (humanoid_hw/ownership_monitor.hpp): the state stream, every message recorded; who else writes on rt/lowcmd;
  // LowCmd messages not ours (ours: exactly `damping`, and only once our writer exists); the motion controller's mode.
  struct Recorded {
    std::int64_t ns;
    hw::LowStateImage image;
  };
  std::vector<Recorded> states;
  states.reserve(static_cast<std::size_t>(1100.0 * (settings.duration_s + settings.wait_s + settings.confirm_s + 10.0)));
  std::atomic<bool> writer_exists{false};
  hw::OwnershipMonitor::Settings monitor_settings;
  monitor_settings.domain = domain;
  monitor_settings.interface = iface;
  monitor_settings.network = network ? &*network : nullptr;
  hw::OwnershipMonitor monitor(
      robot.jointNames(), robot.limits().q_min, robot.limits().q_max, monitor_settings,
      [&](const hw::LowCmdImage& c) { return writer_exists.load() && std::memcmp(&c, &damping, sizeof c) == 0; },
      [&](const hw::LowStateImage& m, std::int64_t t) {  // SDK thread
        if (states.size() < states.capacity()) states.push_back({t, m});
      });
  // The confirmation: a code shown once the session is ready, typed back (on the robot's network, then DAMPING ONLY).
  std::mt19937 rng(static_cast<unsigned>(hw::monotonicNs()));
  g_code = std::to_string(1000 + rng() % 9000);
  g_lines = network ? std::vector<std::string>{g_code, "DAMPING ONLY"} : std::vector<std::string>{g_code};
  const std::string code = g_code;
  std::atomic<bool>& confirmed = g_confirmed;
  std::atomic<bool>& asked = g_asked;
  if (!dry_run) {
    std::thread reader([] {
      hw::Confirmation confirmation(g_lines);
      std::string line;
      while (g_run.load() && std::getline(std::cin, line))
        if (confirmation.feed(line, g_asked.load())) {
          g_confirmed.store(true);
          return;
        }
    });
    reader.detach();  // blocked in getline until a line comes; never joined
  }
  std::signal(SIGINT, [](int) { signalled = 1; });
  std::signal(SIGTERM, [](int) { signalled = 1; });
  std::signal(SIGHUP, [](int) { signalled = 1; });
  std::signal(SIGPIPE, SIG_IGN);

  std::optional<hw::RobotLink> link;
  std::unique_ptr<hw::DampingSender> sender;  // from the confirmation on
  struct Sent {
    std::int64_t ns;
    std::uint32_t faults;
  };
  std::vector<Sent> sent;
  sent.reserve(static_cast<std::size_t>(500.0 * settings.duration_s) + 100);
  float kd_min = 1e9f, kd_max = 0.0f;
  for (std::size_t k = 0; k < static_cast<std::size_t>(hw::kSlots); ++k)
    if (settings.used[k]) kd_min = std::min(kd_min, settings.kd[k]), kd_max = std::max(kd_max, settings.kd[k]);
  const std::string where = !network ? "loopback, domain " + std::to_string(domain)
                            : network->rehearsal() ? "REHEARSAL of the robot's path on loopback, domain " + std::to_string(domain)
                                                   : "THE ROBOT: interface " + iface + ", domain 0";
  std::printf("# stage 2a, damping only (%s): kd %.2f to %.2f N m s/rad, at most %.0f s after confirmation%s\n", where.c_str(), static_cast<double>(kd_min),
              static_cast<double>(kd_max), settings.duration_s, dry_run ? "; DRY RUN: nothing will be sent" : "");
  std::fflush(stdout);
  hw::DampingPhase shown = hw::DampingPhase::Waiting;
  bool dry_run_ready = false;
  std::int64_t next = hw::monotonicNs();
  // A dry run reports every condition once a second, and at its end (D-075: the first unmet condition alone hid the mode query's
  // answer while another writer was present). Nothing is sent in a dry run, so its loop may print.
  const std::int64_t dry_start = next;
  std::int64_t next_report = next + 1000000000;
  auto report = [&](const hw::DampingInputs& in) {
    const char* why = session.notOk(in);
    std::printf("[dry run %4.1f s] usable states %.0f per s, newest message: %s | other writers on rt/lowcmd: %s | LowCmd messages from others: %ld"
                " | the robot's motion controller: %s | %s\n",
                1e-9 * static_cast<double>(in.now_ns - dry_start), in.usable_rate, hw::describeStateFaults(in.state_faults).c_str(), monitor.writersReport().c_str(),
                monitor.foreignMessages(), monitor.modeReport().c_str(), why != nullptr ? why : "every condition holds");
    std::fflush(stdout);
  };
  while (true) {
    next += 2000000;
    apps::sleepUntil(next);
    hw::DampingInputs in;
    monitor.observe(in);
    in.confirmed = confirmed.load();
    in.signal = signalled != 0;
    in.now_ns = hw::monotonicNs();
    // The writer exists only from the operator's confirmation on, made with the observations of that moment (D-074).
    if (!dry_run && in.confirmed && !in.signal && !sender && session.phase() == hw::DampingPhase::Ready && session.notOk(in) == nullptr) {
#if HC_ROBOT_NETWORK
      if (network) link.emplace(hw::grantRobotLink(*network, in, settings.max_state_age_s, settings.min_rate));
#endif
      sender = std::make_unique<hw::DampingSender>(domain, iface, settings, link ? &*link : nullptr);
      writer_exists = true;
      monitor.observe(in);  // creating the writer took time (about 100 ms on loopback): the session decides on what is true after it
      in.now_ns = hw::monotonicNs();
      next = in.now_ns;     // and the 2 ms schedule starts again here: no catch-up of the ticks spent creating it
    }
    const bool send = session.tick(in);
    if (dry_run && (in.now_ns >= next_report || session.phase() == hw::DampingPhase::Ended || session.phase() == hw::DampingPhase::Ready)) {
      next_report += 1000000000;
      report(in);
    }
    if (send) {
      if (!sender) throw std::logic_error("send without a writer");
      // the writer's own bound, independent of the session's
      if (static_cast<double>(in.now_ns - session.activeSince()) >= 1e9 * settings.duration_s) throw std::logic_error("send past the duration");
      const std::uint32_t f = sender->send(damping, in.now_ns);
      if (sent.size() < sent.capacity()) sent.push_back({hw::monotonicNs(), f});
    }
    if (session.phase() != shown) {
      shown = session.phase();
      if (shown == hw::DampingPhase::Ready && dry_run) {
        std::printf("\nDRY RUN, READY: revision, ankle mode, joints, stream, rt/lowcmd (nobody else) and the motion controller (released) are as required.\n"
                    "No writer was created and nothing was sent.\n");
        dry_run_ready = true;
      } else if (shown == hw::DampingPhase::Ready) {
        asked = true;
        std::printf("\nREADY: revision, ankle mode, joints, stream, rt/lowcmd (nobody else) and the motion controller (released) are as required.\n");
        if (network)
          std::printf("Robot fully supported, feet free, emergency stop in hand? Type %s and Enter, then DAMPING ONLY and Enter, to start damping for at most %.0f s "
                      "(Ctrl-C stops).\n", code.c_str(), settings.duration_s);
        else
          std::printf("Robot fully supported, feet free, emergency stop in hand? Type %s and Enter to start damping for at most %.0f s (Ctrl-C stops).\n", code.c_str(),
                      settings.duration_s);
      } else if (shown == hw::DampingPhase::Active) {
        std::printf("ACTIVE: damping is sent\n");
      }
      std::fflush(stdout);
    }
    if (dry_run_ready || session.phase() == hw::DampingPhase::Ended) break;
  }
  const std::int64_t end_ns = hw::monotonicNs();
  g_run = false;
  monitor.stop();  // no more callbacks: `states` is ours (the SDK's subscription itself is never closed, D-067)
  const long n_sent = sender ? sender->sent() : 0, n_refused = sender ? sender->refused() : 0, n_failed = sender ? sender->writeFailures() : 0;
  if (dry_run_ready) std::printf("ENDED: dry run, ready | no writer, nothing sent | LowCmd messages not ours %ld\n", monitor.foreignMessages());
  else
    std::printf("ENDED: %s (%s) | commands sent %ld, refused by the sender %ld, DDS write failures %ld | LowCmd messages not ours %ld\n", hw::endName(session.end()), session.reason(),
                n_sent, n_refused, n_failed, monitor.foreignMessages());
  if (!log_prefix.empty()) {
    std::FILE* f = std::fopen((log_prefix + ".stage2a_commands.csv").c_str(), "w");  // its own names: beside the simulated robot's
    if (!f) throw std::runtime_error("cannot write " + log_prefix + ".stage2a_commands.csv");
    std::fprintf(f, "sent_ns,faults\n");
    for (const Sent& x : sent) std::fprintf(f, "%lld,0x%x\n", static_cast<long long>(x.ns), x.faults);
    std::fclose(f);
    f = std::fopen((log_prefix + ".stage2a_session.txt").c_str(), "w");
    if (f) {
      std::fprintf(f, "end %s\nreason %s\nactive_ns %lld\nend_ns %lld\nsent %ld\nrefused %ld\nwhere %s\ndry_run %d\n", dry_run_ready ? "dry run, ready" : hw::endName(session.end()),
                   session.reason(), static_cast<long long>(session.activeSince()), static_cast<long long>(end_ns), n_sent, n_refused, where.c_str(), dry_run ? 1 : 0);
      std::fclose(f);
    }
    f = std::fopen((log_prefix + ".stage2a_states.raw").c_str(), "wb");  // as g1_hw_observe --raw: scripts/readonly_report.py reads it
    if (f) {
      std::fwrite("HCLOWST1", 1, 8, f);
      for (const Recorded& r : states) {
        std::fwrite(&r.ns, sizeof r.ns, 1, f);
        std::fwrite(&r.image, sizeof r.image, 1, f);
      }
      std::fclose(f);
    }
  }
  if (dry_run_ready) return 0;
  switch (session.end()) {
    case hw::DampingEnd::Time: return 0;
    case hw::DampingEnd::Refused: return 1;
    case hw::DampingEnd::Aborted: return 2;
    default: return 130;
  }
} catch (const std::exception& e) {
  std::fprintf(stderr, "%s: %s\n", argv[0], e.what());
  return 1;
}
