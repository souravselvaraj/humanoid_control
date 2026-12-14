// Sensor-stream fault injection between the simulator and the controller (D-050; SIMULATION ONLY). The controller
// receives deliver(t, fresh) instead of the simulator's observation; during a scheduled window [t0, t0 + duration)
// (up to kMaxWindows, each with its own fault):
//   corrupt       every packet has a NaN joint velocity (invalid content)
//   drop          the previously delivered packet is delivered again (missing packets; a long drop is an outage)
//   delay         the packet from `delay` seconds earlier (late; the first one is also out of order)
//   reorder       every other packet is the one from two ticks earlier (out of order)
//   intermittent  every `period`-th packet is corrupt
// Fixed-capacity history (no allocation after construction).
#pragma once

#include "humanoid_common/types.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace hc::sim {

enum class PacketFault { None, Corrupt, Drop, Delay, Reorder, Intermittent };

inline PacketFault packetFaultFromString(const std::string& s) {
  if (s == "corrupt") return PacketFault::Corrupt;
  if (s == "drop" || s == "outage") return PacketFault::Drop;
  if (s == "delay") return PacketFault::Delay;
  if (s == "reorder") return PacketFault::Reorder;
  if (s == "intermittent") return PacketFault::Intermittent;
  if (s == "none") return PacketFault::None;
  throw std::invalid_argument("unknown packet fault " + s + " (corrupt | drop | outage | delay | reorder | intermittent | none)");
}

class ObservationChannel {
 public:
  static constexpr int kHistory = 64;  // packets (controller ticks) kept for delay and reorder

  explicit ObservationChannel(int nj) {
    for (auto& o : hist_) o.joints.resize(nj);
    out_.joints.resize(nj);
  }
  static constexpr int kMaxWindows = 32;
  // Add a fault window. period: intermittent corruption every `period` packets; delay [s] for PacketFault::Delay;
  // tick [s]: the controller period (delay in packets = delay / tick).
  void schedule(PacketFault kind, double t0, double duration, int period = 10, double delay = 0.015, double tick = 0.002) {
    if (kind == PacketFault::None) return;
    if (n_windows_ == kMaxWindows) throw std::invalid_argument("ObservationChannel: too many windows");
    Window& w = windows_[static_cast<std::size_t>(n_windows_++)];
    w.kind = kind;
    w.t0 = t0;
    w.t1 = t0 + duration;
    w.period = period > 0 ? period : 1;
    w.lag = static_cast<int>(std::lround(delay / tick));
    if (w.lag < 1 || w.lag >= kHistory) throw std::invalid_argument("ObservationChannel: delay out of range");
  }
  const common::RobotObservation& deliver(double t, const common::RobotObservation& fresh) {
    hist_[static_cast<std::size_t>(head_)] = fresh;  // equal sizes: no allocation
    const int now = head_;
    head_ = (head_ + 1) % kHistory;
    ++count_;
    Window* active = nullptr;
    for (int i = 0; i < n_windows_; ++i) {
      Window& w = windows_[static_cast<std::size_t>(i)];
      if (t >= w.t0 - 1e-9 && t < w.t1 - 1e-9) active = &w;
    }
    if (active == nullptr || !have_out_) {
      out_ = fresh;
    } else {
      ++in_window_;
      const long k = ++active->packets;
      switch (active->kind) {
        case PacketFault::Corrupt:
          out_ = fresh;
          out_.joints.dq(3) = std::numeric_limits<double>::quiet_NaN();
          break;
        case PacketFault::Drop: break;  // the previous packet again
        case PacketFault::Delay: out_ = past(now, active->lag); break;
        case PacketFault::Reorder: out_ = (k % 2 == 1) ? past(now, 2) : fresh; break;
        case PacketFault::Intermittent:
          out_ = fresh;
          if (k % active->period == 0) out_.joints.dq(3) = std::numeric_limits<double>::quiet_NaN();
          break;
        case PacketFault::None: out_ = fresh; break;
      }
    }
    have_out_ = true;
    return out_;
  }
  long faultyPackets() const { return in_window_; }

 private:
  const common::RobotObservation& past(int now, int k) const {
    const int n = static_cast<int>(std::min<long>(count_ - 1, k));
    return hist_[static_cast<std::size_t>((now - n + kHistory) % kHistory)];
  }
  std::array<common::RobotObservation, kHistory> hist_;
  common::RobotObservation out_;
  int head_ = 0;
  long count_ = 0, in_window_ = 0;
  bool have_out_ = false;
  struct Window {
    PacketFault kind = PacketFault::None;
    double t0 = 0.0, t1 = 0.0;
    int period = 10, lag = 8;
    long packets = 0;
  };
  std::array<Window, kMaxWindows> windows_{};
  int n_windows_ = 0;
};

}  // namespace hc::sim
