#include "humanoid_hw/ownership_monitor.hpp"

#include "humanoid_hw/low_state_observer.hpp"
#include "humanoid_hw/publisher_watch.hpp"

#include <chrono>
#include <utility>

namespace hc::hw {

OwnershipMonitor::OwnershipMonitor(const std::vector<std::string>& joints, const Eigen::VectorXd& q_min, const Eigen::VectorXd& q_max, Settings settings, IsOurs ours,
                                   OnState on_state)
    : s_(std::move(settings)), ours_(std::move(ours)), on_state_(std::move(on_state)), receiver_(joints, q_min, q_max, s_.receiver), last_(sized(joints.size())),
      received_(last_.observation), newest_(last_.observation), link_(last_) {
  // Listening first; the query, which transmits, checks its channel itself (requireQueryChannel).
  observer_ = std::make_unique<LowStateObserver>(s_.domain, s_.interface, [this](const LowStateImage& m, std::int64_t t) { onState(m, t); });
  watch_ = std::make_unique<PublisherWatch>(s_.domain, s_.interface);
  listener_ = std::make_unique<LowCmdListener>(s_.domain, s_.interface, [this](const LowCmdImage& c, std::int64_t) {
    if (!ours_ || !ours_(c)) foreign_messages_.fetch_add(1, std::memory_order_relaxed);
  });
  query_ = std::make_unique<ModeQuery>(s_.domain, s_.interface, s_.mode_timeout_s, s_.network);
  watcher_ = std::thread([this] {
    const std::int64_t t0 = monotonicNs();
    while (run_.load()) {
      int n = 0;
      std::string names;
      try {
        for (const Publisher& p : watch_->publishers("rt/lowcmd"))
          if (!p.own) {
            ++n;
            names += (names.empty() ? "" : "; ") + (p.process.empty() ? std::string("an unnamed process") : p.process) + " (participant " + p.participant + ")";
          }
      } catch (const std::exception& e) {
        n = 1;  // cannot tell: somebody
        names = std::string("discovery failed: ") + e.what();
      }
      {
        const std::lock_guard<std::mutex> lock(report_mutex_);
        writers_ = names;
      }
      // Discovery needs a moment after joining: an empty answer in the first second is not "nobody" (stays unknown, -1).
      if (n > 0 || monotonicNs() - t0 >= 1000000000) foreign_writers_.store(n);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  });
  asker_ = std::thread([this] {
    while (run_.load()) {
      const ModeAnswer a = query_->check();
      mode_released_.store(a.released());
      {
        const std::lock_guard<std::mutex> lock(report_mutex_);
        last_answer_ = a;
        asked_ = true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<long>(1e3 * s_.mode_period_s)));
    }
  });
}

OwnershipMonitor::Link OwnershipMonitor::sized(std::size_t joints) {
  Link l;
  l.observation.joints.resize(static_cast<int>(joints));
  return l;
}

OwnershipMonitor::~OwnershipMonitor() { stop(); }

std::string OwnershipMonitor::modeReport() const {
  const std::lock_guard<std::mutex> lock(report_mutex_);
  if (!asked_) return "not asked yet";
  if (last_answer_.code != 0) return "no answer (code " + std::to_string(last_answer_.code) + ")";
  if (last_answer_.name.empty()) return "released (no motion controller active; form \"" + last_answer_.form + "\")";
  return "ACTIVE: \"" + last_answer_.name + "\" (form \"" + last_answer_.form + "\")";
}

std::string OwnershipMonitor::writersReport() const {
  const std::lock_guard<std::mutex> lock(report_mutex_);
  return writers_.empty() ? "none seen" : writers_;
}

void OwnershipMonitor::stop() {
  if (!run_.exchange(false)) return;
  if (watcher_.joinable()) watcher_.join();
  if (asker_.joinable()) asker_.join();
  observer_.reset();  // no more state callbacks (the SDK's subscription itself is never closed, D-067)
  listener_.reset();  // no more LowCmd callbacks
}

void OwnershipMonitor::onState(const LowStateImage& m, std::int64_t t) {  // SDK thread
  if (on_state_) on_state_(m, t);
  const std::uint32_t f = receiver_.receive(m, t, received_);
  if (bucket_start_ == 0) bucket_start_ = t;
  while (t - bucket_start_ >= 100000000) {
    bucket_ = (bucket_ + 1) % 11;
    buckets_[static_cast<std::size_t>(bucket_)] = 0;
    bucket_start_ += 100000000;
  }
  last_.faults = f;
  if (!(f & kStateRejects)) {
    ++buckets_[static_cast<std::size_t>(bucket_)];
    last_.usable_ns = t;
    last_.have_usable = true;
    last_.observation = received_;
  }
  long n = 0;
  for (std::size_t b = 0; b < buckets_.size(); ++b)
    if (static_cast<int>(b) != bucket_) n += buckets_[b];
  last_.usable_rate = static_cast<double>(n);  // per second: the ten completed buckets of 100 ms (the current one is partial)
  link_.back() = last_;
  link_.publish();
}

void OwnershipMonitor::observe(DampingInputs& in) {
  link_.update();
  const Link& l = link_.front();
  in.have_state = l.have_usable;
  in.state_ns = l.usable_ns;
  in.state_faults = l.faults;
  in.usable_rate = l.usable_rate;
  if (l.have_usable) newest_ = l.observation;
  in.foreign_writers = foreign_writers_.load();
  in.foreign_traffic = foreign_messages_.load() > 0;
  in.mode_released = mode_released_.load();
}

}  // namespace hc::hw
