// RobotIO over DDS (M12): the same interface as the MuJoCo backend, for a robot - so far a simulated one - that speaks
// Unitree's rt/lowstate and rt/lowcmd. Loopback only, unless given a RobotLink (robot build only, after the launch gate; D-074).
//
// Threads and ownership (no locks; every hand-over is a triple buffer):
//   SDK receive thread   StateReceiver: image -> observation; publishes to the control thread and to the writer
//   control thread       read(): newest usable observation; write(): packs the command, stamps it, wakes the writer.
//                        Neither allocates, blocks nor touches DDS.
//   writer thread        owns the CommandCertifier and the publisher: newest state -> certifier -> certified command -> DDS.
//                        If no new command arrives it re-offers the last one, which the certifier refuses once it is older
//                        than max_command_age_s: a dead or blocked control thread ends in damping, not in a held torque.
// Nothing is sent before the first write(); the destructor ends with damping. Time is the host's monotonic clock; observation time is the receive time.
#pragma once

#include "humanoid_common/robot_io.hpp"
#include "humanoid_common/triple_buffer.hpp"
#include "humanoid_hw/command_certifier.hpp"
#include "humanoid_hw/low_cmd_channel.hpp"
#include "humanoid_hw/low_state_observer.hpp"
#include "humanoid_hw/publisher_watch.hpp"
#include "humanoid_hw/state_receiver.hpp"

#include <semaphore.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace hc::hw {

struct DdsRobotIOSettings {
  int domain = 1;
  std::string interface = "lo";
  CertifierSettings certifier;
  StateReceiverSettings receiver;
  int writer_cpu = -1;           // pin the writer thread (own thread only); -1: not pinned
  double writer_timeout_s = 0.002;  // how often an idle writer looks at the command's age
  // Commands from anyone else on the command topic (PublisherWatch, 10 Hz): never arm, and disarm for good (kCmdConflict).
  bool refuse_conflicts = true;
  // The permission to command the robot's network (launch_gate.hpp, D-074; robot build only). nullptr: loopback only, as before.
  // With one, domain and interface must be its network's, and refuse_conflicts must stay true.
  const RobotLink* link = nullptr;
  // D-075, EVALUATION ONLY (loopback): on another writer, send nothing more at once (no damping, no last word) instead of
  // damping. Not decided for the robot: that depends on what its firmware does when commands stop, which is unknown.
  bool conflict_silence = false;
  std::size_t record = 0;           // keep the timing of this many messages each way (preallocated; stateLog, wireLog)
};

// What the operating system did to a thread up to a moment: memory stalls and preemptions (getrusage, RUSAGE_THREAD).
struct ThreadCounters {
  long major_faults = 0, minor_faults = 0, involuntary_switches = 0;
};
ThreadCounters threadCounters();

// One received state: who sent it when is in tick and reserve (a simulated robot stamps reserve; see apps/dds_common.hpp).
struct StateRecord {
  std::int64_t receive_ns = 0;
  std::uint64_t seq = 0;          // of the observation made from it; 0: rejected
  std::uint32_t tick = 0, faults = 0;
  std::array<std::uint32_t, 4> reserve{};
  ThreadCounters thread;          // the receive thread
};
// One command: computed (write()), taken by the writer, certified and handed to DDS.
struct WireRecord {
  std::uint64_t seq = 0;
  std::int64_t stamp_ns = 0, taken_ns = 0, certified_ns = 0, sent_ns = 0;
  std::uint32_t faults = 0;
  bool damping = false;
  int slot = -1, torque_slot = -1, step_slot = -1;   // of the certificate: at fault, highest torque, largest change
  double torque_ratio = 0.0, step_ratio = 0.0;
  ThreadCounters thread;          // the writer thread
};

// Snapshot of the link as the receive thread last saw it.
struct LinkStatus {
  std::uint32_t faults = 0;  // of the newest message
  StreamTiming timing;
};
// What the writer did (read from any thread).
struct WriterStatus {
  std::uint32_t last_faults = 0, latched_faults = 0;
  long certified = 0, damped = 0;
  bool armed = false;
  std::int64_t last_write_to_wire_ns = 0, max_write_to_wire_ns = 0;  // write() to the return of the DDS write
  std::int64_t last_sent_ns = 0;  // when the writer last finished sending (0: nothing yet): its own sign of life
  long write_failures = 0;        // DDS refused the message
};

class DdsRobotIO final : public common::RobotIO {
 public:
  DdsRobotIO(const std::vector<std::string>& joints, const Eigen::VectorXd& q_min, const Eigen::VectorXd& q_max, const DdsRobotIOSettings& settings);
  ~DdsRobotIO() override;
  DdsRobotIO(const DdsRobotIO&) = delete;
  DdsRobotIO& operator=(const DdsRobotIO&) = delete;

  bool read(common::RobotObservation& observation) override;
  // Control thread: sleeps until a usable state received after after_ns is there (true) or until until_ns (false). This is
  // how a control tick is paced: the robot and this computer have separate clocks, and a tick on its own 2 ms timer drifts
  // through the arrival time, where jitter makes it read some states twice and miss others on a healthy link (D-067).
  // (TickPacer decides after_ns and until_ns.)
  bool waitForState(std::int64_t after_ns, std::int64_t until_ns);
  // The state behind the last read(): its message's record (thread counters excluded).
  const StateRecord& stateInfo() const { return info_; }
  std::uint64_t lastCommand() const { return seq_; }  // sequence number of the last write()
  // Ends with damping, stops the writer. Afterwards the logs may be read. The destructor calls it.
  void stop();
  const std::vector<StateRecord>& stateLog() const { return state_log_; }  // after stop()
  const std::vector<WireRecord>& wireLog() const { return wire_log_; }     // after stop()
  std::vector<Publisher> commandPublishers() { return watch_ ? watch_->publishers("rt/lowcmd") : std::vector<Publisher>{}; }  // allocates
  int foreignPublishers() const { return foreign_.load(std::memory_order_relaxed); }  // -1: not looked yet
  void write(const common::MotorCommand& command) override;
  const std::vector<std::string>& jointNames() const override { return joints_; }

  // Operator action: the writer arms the certifier at its next turn if the state allows it. Poll writerStatus().armed.
  // The request stands until it succeeds or is withdrawn by requestDisarm().
  void requestArm() { arm_request_.store(true, std::memory_order_release); }
  void requestDisarm() { disarm_request_.store(true, std::memory_order_release); }
  const LinkStatus& link() {  // control thread
    link_.update();
    return link_.front();
  }
  WriterStatus writerStatus() const;

 private:
  struct StateForWriter {
    LowStateImage image;
    std::int64_t receive_ns = 0;
  };
  struct StateForControl {
    common::RobotObservation observation;
    StateRecord record;
  };
  struct CommandForWriter {
    LowCmdImage image;
    CommandStamp stamp;
  };
  void onState(const LowStateImage& image, std::int64_t receive_ns);
  void writerLoop();

  std::vector<std::string> joints_;
  std::vector<int> slots_;
  DdsRobotIOSettings s_;
  StateReceiver receiver_;             // receive thread
  common::RobotObservation received_;  // receive thread
  common::TripleBuffer<StateForControl> observations_;
  StateRecord info_;                   // control thread
  std::vector<StateRecord> state_log_;  // receive thread until stop()
  std::vector<WireRecord> wire_log_;    // writer thread until stop()
  common::TripleBuffer<StateForWriter> states_;
  common::TripleBuffer<LinkStatus> link_;
  common::TripleBuffer<CommandForWriter> commands_;
  std::uint64_t seq_ = 0;       // control thread
  bool have_observation_ = false;
  CommandCertifier certifier_;  // writer thread
  sem_t wake_;        // posted by write(), awaited by the writer
  sem_t state_wake_;  // posted by the receive thread for each usable state, awaited by the control thread
  std::atomic<bool> run_{true}, arm_request_{false}, disarm_request_{false}, armed_{false};
  std::atomic<std::uint32_t> last_faults_{0}, latched_faults_{0};
  std::atomic<long> certified_{0}, damped_{0};
  std::atomic<std::int64_t> last_wire_ns_{0}, max_wire_ns_{0}, last_sent_ns_{0};
  std::atomic<long> write_failures_{0};
  bool silenced_ = false;  // the writer thread's (conflict_silence)
  std::unique_ptr<LowCmdChannel> channel_;
  std::unique_ptr<LowStateObserver> observer_;
  std::thread writer_, watch_thread_;
  std::atomic<int> foreign_{-1};
  std::unique_ptr<PublisherWatch> watch_;
};

}  // namespace hc::hw
