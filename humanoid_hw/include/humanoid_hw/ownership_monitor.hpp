// The observations of a launch gate (D-073, D-074): everything ownershipNotOk() (launch_gate.hpp) judges, gathered on the DDS
// side. Taken out of g1_stage2a_damping unchanged, so that the controller's gate (g1_dds_control --hardware) judges the same
// observations with the same conditions.
//   - the robot's state stream: StateReceiver (checksum, revision, ankle mode, faults); usable states per second, counted over
//     the ten complete buckets of 100 ms before the current one;
//   - who else may write on rt/lowcmd: PublisherWatch (discovery), every 100 ms; an error counts as somebody; no answer counts
//     as known only after 1 s (discovery needs a moment: an empty first answer is not "nobody");
//   - LowCmd messages that are not ours: LowCmdListener (`ours` decides; without it every message is somebody else's);
//   - the robot's motion controller: ModeQuery (CheckMode only) every 0.5 s. It transmits a request, so on the robot's network
//     it needs a RobotNetwork; without one, loopback only.
// Its threads and callbacks end with stop() (or the destructor); the SDK's subscriptions themselves stay (D-067).
#pragma once

#include "humanoid_common/robot_io.hpp"
#include "humanoid_common/triple_buffer.hpp"
#include "humanoid_hw/damping_session.hpp"
#include "humanoid_hw/launch_gate.hpp"
#include "humanoid_hw/ownership_dds.hpp"
#include "humanoid_hw/state_receiver.hpp"

#include <Eigen/Core>

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace hc::hw {

class LowStateObserver;
class PublisherWatch;

class OwnershipMonitor {
 public:
  using IsOurs = std::function<bool(const LowCmdImage&)>;                      // on the SDK's thread
  using OnState = std::function<void(const LowStateImage&, std::int64_t)>;     // every message, on the SDK's thread (recording)
  struct Settings {
    int domain = 77;
    std::string interface = "lo";
    const RobotNetwork* network = nullptr;  // the checked robot network (or a rehearsal); nullptr: loopback only
    StateReceiverSettings receiver;
    double mode_period_s = 0.5, mode_timeout_s = 1.0;
  };
  OwnershipMonitor(const std::vector<std::string>& joints, const Eigen::VectorXd& q_min, const Eigen::VectorXd& q_max, Settings settings, IsOurs ours = {},
                   OnState on_state = {});
  ~OwnershipMonitor();
  OwnershipMonitor(const OwnershipMonitor&) = delete;
  OwnershipMonitor& operator=(const OwnershipMonitor&) = delete;

  // Fills have_state, state_ns, state_faults, usable_rate, foreign_writers, foreign_traffic and mode_released of `in` with the
  // newest of each; leaves now_ns, confirmed and signal alone. One thread (the program's loop).
  void observe(DampingInputs& in);
  // The newest usable state, as of the last observe() (valid if that set have_state).
  const common::RobotObservation& newest() const { return newest_; }
  long foreignMessages() const { return foreign_messages_.load(std::memory_order_relaxed); }
  // For an operator's report (a dry run; allocates, takes a lock: never from a control loop): the motion controller's last answer
  // ("released", "active: NAME (form F)" or "no answer (code C)") and the other writers on rt/lowcmd as discovery names them.
  std::string modeReport() const;
  std::string writersReport() const;
  // Ends the two threads and the state and LowCmd callbacks; observe() keeps the last values. Idempotent.
  void stop();

 private:
  struct Link {
    std::uint32_t faults = 0;
    std::int64_t usable_ns = 0;
    bool have_usable = false;
    double usable_rate = 0.0;
    common::RobotObservation observation;
  };
  void onState(const LowStateImage& m, std::int64_t t);
  static Link sized(std::size_t joints);

  Settings s_;
  IsOurs ours_;
  OnState on_state_;
  StateReceiver receiver_;
  Link last_;  // the SDK thread's (declared before link_, which is built from it)
  common::RobotObservation received_, newest_;
  common::TripleBuffer<Link> link_;
  std::array<long, 11> buckets_{};  // usable states per 100 ms: the current one and the ten before it
  std::int64_t bucket_start_ = 0;
  int bucket_ = 0;
  std::atomic<int> foreign_writers_{-1}, mode_released_{-1};
  std::atomic<long> foreign_messages_{0};
  std::atomic<bool> run_{true};
  std::unique_ptr<LowStateObserver> observer_;
  std::unique_ptr<PublisherWatch> watch_;
  std::unique_ptr<LowCmdListener> listener_;
  std::unique_ptr<ModeQuery> query_;
  std::thread watcher_, asker_;
  mutable std::mutex report_mutex_;
  ModeAnswer last_answer_;
  std::string writers_;
  bool asked_ = false;
};

}  // namespace hc::hw
