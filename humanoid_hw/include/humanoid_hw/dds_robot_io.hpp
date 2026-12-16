// RobotIO over DDS (M12): the same interface as the MuJoCo backend, for a robot - so far a simulated one - that speaks
// Unitree's rt/lowstate and rt/lowcmd. SIMULATION ONLY (LowCmdChannel refuses anything but loopback).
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
#include "humanoid_hw/state_receiver.hpp"

#include <semaphore.h>

#include <atomic>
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
  bool waitForState(std::int64_t after_ns, std::int64_t until_ns);
  void write(const common::MotorCommand& command) override;
  const std::vector<std::string>& jointNames() const override { return joints_; }

  // Operator action: the writer arms the certifier at its next turn if the state allows it. Poll writerStatus().armed.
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
  common::TripleBuffer<common::RobotObservation> observations_;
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
  std::atomic<std::int64_t> last_wire_ns_{0}, max_wire_ns_{0};
  std::unique_ptr<LowCmdChannel> channel_;
  std::unique_ptr<LowStateObserver> observer_;
  std::thread writer_;
};

}  // namespace hc::hw
