// g1_stage2a_damping: stage 2a of commissioning, damping only (docs/HARDWARE_COMMISSIONING.md, D-073). LOOPBACK ONLY: the command
// channel refuses every interface but "lo" and DDS domain 0; nothing here lifts that.
//   g1_stage2a_damping --config stage2a_damping.conf [--domain 77] [--log PREFIX]
// Independent of the locomotion controller: no MPC, no WBC, no estimator, no simulator. Sends one command, pure damping (kp 0,
// tau 0, dq 0, kd per joint from the configuration, at most 3), every 2 ms, and only between the operator's confirmation and the
// end. The safe state is silence (humanoid_hw/damping_session.hpp has the state table). The operator confirms by typing a
// code shown on the terminal; there is no option that skips it, and stdin must be a terminal.
// Exit code: 0 the duration was reached; 1 refused, nothing sent; 2 aborted; 130 stopped by a signal.
#include "dds_common.hpp"
#include "humanoid_common/triple_buffer.hpp"
#include "humanoid_hw/damping_session.hpp"
#include "humanoid_hw/low_cmd_channel.hpp"
#include "humanoid_hw/low_state_observer.hpp"
#include "humanoid_hw/ownership_dds.hpp"
#include "humanoid_hw/publisher_watch.hpp"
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
#include <mutex>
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

// What the receive thread hands over: the newest message's faults, the newest usable state's time, the usable rate.
struct Link {
  std::uint32_t faults = 0;
  std::int64_t usable_ns = 0;
  bool have_usable = false;
  double usable_rate = 0.0;
};
}  // namespace

int main(int argc, char** argv) try {
  std::string config, log_prefix;
  int domain = 77;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (++i >= argc) throw std::runtime_error(a + " needs a value");
      return argv[i];
    };
    if (a == "--config") config = next();
    else if (a == "--domain") domain = std::stoi(next());
    else if (a == "--log") log_prefix = next();
    else throw std::runtime_error("unknown option " + a);
  }
  if (config.empty()) throw std::runtime_error("--config FILE is required");
  if (!isatty(STDIN_FILENO)) throw std::runtime_error("the confirmation is typed in a terminal: stdin is not one");
  const std::string iface = "lo";
  hw::requireSimulationChannel(domain, iface);  // before anything joins DDS

  const model::RobotModel robot(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf");
  const hw::DampingSettings settings = hw::loadDampingSettings(config, robot.jointNames());
  hw::DampingSession session(settings);
  const hw::LowCmdImage damping = hw::dampingImage(settings);
  if (hw::dampingFaults(damping, settings) != 0) throw std::logic_error("the damping command fails its own check");

  // Observation: every message, recorded; usable states counted per 100 ms for the rate.
  hw::StateReceiver receiver(robot.jointNames(), robot.limits().q_min, robot.limits().q_max);
  common::TripleBuffer<Link> link;
  struct Recorded {
    std::int64_t ns;
    hw::LowStateImage image;
  };
  std::vector<Recorded> states;
  states.reserve(static_cast<std::size_t>(1100.0 * (settings.duration_s + settings.wait_s + settings.confirm_s + 10.0)));
  std::array<long, 11> buckets{};  // usable states per 100 ms: the current one and the ten before it
  std::int64_t bucket_start = 0;
  int bucket = 0;
  Link last;
  common::RobotObservation obs;
  obs.joints.resize(robot.kNj);
  auto observer = std::make_unique<hw::LowStateObserver>(domain, iface, [&](const hw::LowStateImage& m, std::int64_t t) {  // SDK thread
    if (states.size() < states.capacity()) states.push_back({t, m});
    const std::uint32_t f = receiver.receive(m, t, obs);
    if (bucket_start == 0) bucket_start = t;
    while (t - bucket_start >= 100000000) {
      bucket = (bucket + 1) % 11;
      buckets[static_cast<std::size_t>(bucket)] = 0;
      bucket_start += 100000000;
    }
    last.faults = f;
    if (!(f & hw::kStateRejects)) {
      ++buckets[static_cast<std::size_t>(bucket)];
      last.usable_ns = t;
      last.have_usable = true;
    }
    long n = 0;
    for (std::size_t b = 0; b < buckets.size(); ++b)
      if (static_cast<int>(b) != bucket) n += buckets[b];
    last.usable_rate = static_cast<double>(n);  // per second: the ten completed buckets of 100 ms (the current one is partial)
    link.back() = last;
    link.publish();
  });
  // Who else writes on rt/lowcmd, and does anything else arrive there.
  hw::PublisherWatch watch(domain, iface);
  std::atomic<int> foreign_writers{-1}, mode_released{-1};
  std::atomic<long> foreign_messages{0};
  hw::LowCmdListener listener(domain, iface, [&](const hw::LowCmdImage& c, std::int64_t) {  // ours is exactly `damping`
    if (std::memcmp(&c, &damping, sizeof c) != 0) foreign_messages.fetch_add(1, std::memory_order_relaxed);
  });
  hw::ModeQuery query(domain, iface, 1.0);
  std::atomic<bool> run{true};
  std::thread watcher([&] {
    while (run.load()) {
      int n = 0;
      try {
        for (const hw::Publisher& p : watch.publishers("rt/lowcmd")) n += !p.own;
      } catch (const std::exception&) {
        n = 1;  // cannot tell: somebody
      }
      foreign_writers.store(n);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  });
  std::thread asker([&] {
    while (run.load()) {
      mode_released.store(query.check().released());
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
  });
  // The confirmation: a code shown once the session is ready, typed back.
  std::mt19937 rng(static_cast<unsigned>(hw::monotonicNs()));
  g_code = std::to_string(1000 + rng() % 9000);
  const std::string code = g_code;
  std::atomic<bool>& confirmed = g_confirmed;
  std::atomic<bool>& asked = g_asked;
  std::thread reader([] {
    std::string line;
    while (g_run.load() && std::getline(std::cin, line))
      if (g_asked.load() && line == g_code) {
        g_confirmed.store(true);
        return;
      }
  });
  reader.detach();  // blocked in getline until a line comes; never joined
  std::signal(SIGINT, [](int) { signalled = 1; });
  std::signal(SIGTERM, [](int) { signalled = 1; });
  std::signal(SIGHUP, [](int) { signalled = 1; });
  std::signal(SIGPIPE, SIG_IGN);

  hw::DampingSender sender(domain, iface, settings);
  struct Sent {
    std::int64_t ns;
    std::uint32_t faults;
  };
  std::vector<Sent> sent;
  sent.reserve(static_cast<std::size_t>(500.0 * settings.duration_s) + 100);
  float kd_min = 1e9f, kd_max = 0.0f;
  for (std::size_t k = 0; k < static_cast<std::size_t>(hw::kSlots); ++k)
    if (settings.used[k]) kd_min = std::min(kd_min, settings.kd[k]), kd_max = std::max(kd_max, settings.kd[k]);
  std::printf("# stage 2a, damping only (loopback, domain %d): kd %.2f to %.2f N m s/rad, at most %.0f s after confirmation\n", domain, static_cast<double>(kd_min),
              static_cast<double>(kd_max), settings.duration_s);
  std::fflush(stdout);
  hw::DampingPhase shown = hw::DampingPhase::Waiting;
  std::int64_t next = hw::monotonicNs();
  while (true) {
    next += 2000000;
    apps::sleepUntil(next);
    link.update();
    const Link& l = link.front();
    hw::DampingInputs in;
    in.now_ns = hw::monotonicNs();
    in.have_state = l.have_usable;
    in.state_ns = l.usable_ns;
    in.state_faults = l.faults;
    in.usable_rate = l.usable_rate;
    in.foreign_writers = foreign_writers.load();
    in.foreign_traffic = foreign_messages.load() > 0;
    in.mode_released = mode_released.load();
    in.confirmed = confirmed.load();
    in.signal = signalled != 0;
    const bool send = session.tick(in);
    if (send) {
      // the writer's own bound, independent of the session's
      if (static_cast<double>(in.now_ns - session.activeSince()) >= 1e9 * settings.duration_s) throw std::logic_error("send past the duration");
      const std::uint32_t f = sender.send(damping, in.now_ns);
      if (sent.size() < sent.capacity()) sent.push_back({hw::monotonicNs(), f});
    }
    if (session.phase() != shown) {
      shown = session.phase();
      if (shown == hw::DampingPhase::Ready) {
        asked = true;
        std::printf("\nREADY: revision, ankle mode, joints, stream, rt/lowcmd (nobody else) and the motion controller (released) are as required.\n"
                    "Robot fully supported, feet free, emergency stop in hand? Type %s and Enter to start damping for at most %.0f s (Ctrl-C stops).\n",
                    code.c_str(), settings.duration_s);
      } else if (shown == hw::DampingPhase::Active) {
        std::printf("ACTIVE: damping is sent\n");
      }
      std::fflush(stdout);
    }
    if (session.phase() == hw::DampingPhase::Ended) break;
  }
  const std::int64_t end_ns = hw::monotonicNs();
  run = false;
  g_run = false;
  watcher.join();
  asker.join();
  observer.reset();  // no more callbacks: `states` is ours (the SDK's subscription itself is never closed, D-067)
  std::printf("ENDED: %s (%s) | commands sent %ld, refused by the sender %ld, DDS write failures %ld | LowCmd messages not ours %ld\n", hw::endName(session.end()), session.reason(),
              sender.sent(), sender.refused(), sender.writeFailures(), foreign_messages.load());
  if (!log_prefix.empty()) {
    std::FILE* f = std::fopen((log_prefix + ".stage2a_commands.csv").c_str(), "w");  // its own names: beside the simulated robot's
    if (!f) throw std::runtime_error("cannot write " + log_prefix + ".stage2a_commands.csv");
    std::fprintf(f, "sent_ns,faults\n");
    for (const Sent& x : sent) std::fprintf(f, "%lld,0x%x\n", static_cast<long long>(x.ns), x.faults);
    std::fclose(f);
    f = std::fopen((log_prefix + ".stage2a_session.txt").c_str(), "w");
    if (f) {
      std::fprintf(f, "end %s\nreason %s\nactive_ns %lld\nend_ns %lld\nsent %ld\nrefused %ld\n", hw::endName(session.end()), session.reason(), static_cast<long long>(session.activeSince()),
                   static_cast<long long>(end_ns), sender.sent(), sender.refused());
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
