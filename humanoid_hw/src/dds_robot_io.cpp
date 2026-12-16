#include "humanoid_hw/dds_robot_io.hpp"

#include <pthread.h>
#include <sched.h>
#include <time.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <stdexcept>

namespace hc::hw {

namespace {
common::RobotObservation sized(std::size_t joints) {
  common::RobotObservation o;
  o.joints.resize(static_cast<int>(joints));
  return o;
}
}  // namespace

DdsRobotIO::DdsRobotIO(const std::vector<std::string>& joints, const Eigen::VectorXd& q_min, const Eigen::VectorXd& q_max, const DdsRobotIOSettings& settings)
    : joints_(joints), slots_(slotsOf(joints)), s_(settings), receiver_(joints, q_min, q_max, settings.receiver), received_(sized(joints.size())), observations_(received_), certifier_(settings.certifier) {
  requireSimulationChannel(s_.domain, s_.interface);
  if (sem_init(&wake_, 0, 0) != 0 || sem_init(&state_wake_, 0, 0) != 0) throw std::runtime_error("DdsRobotIO: sem_init failed");
  channel_ = std::make_unique<LowCmdChannel>(s_.domain, s_.interface, certifier_);
  writer_ = std::thread([this] { writerLoop(); });
  if (s_.writer_cpu >= 0) {
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(static_cast<std::size_t>(s_.writer_cpu), &set);
    pthread_setaffinity_np(writer_.native_handle(), sizeof set, &set);
  }
  observer_ = std::make_unique<LowStateObserver>(s_.domain, s_.interface, [this](const LowStateImage& m, std::int64_t t) { onState(m, t); });
}

DdsRobotIO::~DdsRobotIO() {
  observer_.reset();  // no more callbacks
  run_.store(false, std::memory_order_release);
  sem_post(&wake_);
  if (writer_.joinable()) writer_.join();
  sem_destroy(&wake_);
  sem_destroy(&state_wake_);
}

void DdsRobotIO::onState(const LowStateImage& image, std::int64_t receive_ns) {
  const std::uint32_t faults = receiver_.receive(image, receive_ns, received_);
  if (!(faults & kStateRejects)) {
    observations_.back() = received_;
    observations_.publish();
    sem_post(&state_wake_);
  }
  states_.back().image = image;  // unfiltered: the certifier judges it by itself
  states_.back().receive_ns = receive_ns;
  states_.publish();
  link_.back() = {faults, receiver_.timing()};
  link_.publish();
}

bool DdsRobotIO::read(common::RobotObservation& observation) {
  have_observation_ = observations_.update() || have_observation_;
  if (!have_observation_) return false;
  observation = observations_.front();
  return true;
}

bool DdsRobotIO::waitForState(std::int64_t after_ns, std::int64_t until_ns) {
  const timespec until{static_cast<time_t>(until_ns / 1000000000), static_cast<long>(until_ns % 1000000000)};
  while (true) {
    while (sem_trywait(&state_wake_) == 0) {  // wake-ups for states already taken
    }
    have_observation_ = observations_.update() || have_observation_;
    if (have_observation_ && observations_.front().t_ns > after_ns) return true;
    if (sem_clockwait(&state_wake_, CLOCK_MONOTONIC, &until) != 0 && errno != EINTR) return false;
  }
}

void DdsRobotIO::write(const common::MotorCommand& command) {
  CommandForWriter& c = commands_.back();
  c.image = LowCmdImage{};
  c.image.mode_machine = s_.certifier.mode_machine;
  for (std::size_t j = 0; j < slots_.size(); ++j) {
    MotorCmdImage& m = c.image.motor[static_cast<std::size_t>(slots_[j])];
    const auto i = static_cast<Eigen::Index>(j);
    m.mode = 1;
    m.q = static_cast<float>(command.q_des(i));
    m.dq = static_cast<float>(command.dq_des(i));
    m.tau = static_cast<float>(command.tau_ff(i));
    m.kp = static_cast<float>(command.kp(i));
    m.kd = static_cast<float>(command.kd(i));
  }
  c.stamp = {++seq_, monotonicNs()};
  commands_.publish();
  sem_post(&wake_);
}

void DdsRobotIO::writerLoop() {
  bool started = false, new_command = false;
  while (true) {
    timespec deadline{};
    clock_gettime(CLOCK_MONOTONIC, &deadline);
    deadline.tv_nsec += static_cast<long>(1e9 * s_.writer_timeout_s);
    while (deadline.tv_nsec >= 1000000000L) {
      deadline.tv_nsec -= 1000000000L;
      ++deadline.tv_sec;
    }
    while (sem_clockwait(&wake_, CLOCK_MONOTONIC, &deadline) != 0 && errno == EINTR) {
    }
    while (sem_trywait(&wake_) == 0) {  // several wake-ups, one turn: the newest command counts
    }
    if (!run_.load(std::memory_order_acquire)) {
      // The last word is damping, repeated because a single message can be lost. (A killed process cannot say it.)
      for (int i = 0; started && i < 5; ++i) {
        LowCmdImage out = certifier_.dampingCommand();
        channel_->send(out, {}, monotonicNs());
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
      return;
    }
    // The clock is read after both hand-overs: a command or state taken later than `now` would look as if it came from the
    // future and be refused.
    new_command = commands_.update();
    if (states_.update()) certifier_.observe(states_.front().image, states_.front().receive_ns);
    const std::int64_t now = monotonicNs();
    if (disarm_request_.exchange(false, std::memory_order_acq_rel)) certifier_.disarm();
    if (arm_request_.exchange(false, std::memory_order_acq_rel)) certifier_.arm(now);
    started = started || new_command;
    const CommandForWriter& c = commands_.front();
    // Between commands there is nothing to say until the last one is too old; then the certifier turns it into damping.
    if (started && (new_command || 1e-9 * static_cast<double>(now - c.stamp.t_ns) > s_.certifier.max_command_age_s)) {
      LowCmdImage out = c.image;
      const Certificate r = channel_->send(out, c.stamp, now);
      last_faults_.store(r.faults, std::memory_order_relaxed);
      if (r.passed) certified_.fetch_add(1, std::memory_order_relaxed);
      else damped_.fetch_add(1, std::memory_order_relaxed);
      if (new_command) {
        const std::int64_t wire = monotonicNs() - c.stamp.t_ns;
        last_wire_ns_.store(wire, std::memory_order_relaxed);
        max_wire_ns_.store(std::max(max_wire_ns_.load(std::memory_order_relaxed), wire), std::memory_order_relaxed);
      }
    }
    armed_.store(certifier_.armed(), std::memory_order_relaxed);
    latched_faults_.store(certifier_.latchedFaults(), std::memory_order_relaxed);
  }
}

WriterStatus DdsRobotIO::writerStatus() const {
  WriterStatus w;
  w.last_faults = last_faults_.load(std::memory_order_relaxed);
  w.latched_faults = latched_faults_.load(std::memory_order_relaxed);
  w.certified = certified_.load(std::memory_order_relaxed);
  w.damped = damped_.load(std::memory_order_relaxed);
  w.armed = armed_.load(std::memory_order_relaxed);
  w.last_write_to_wire_ns = last_wire_ns_.load(std::memory_order_relaxed);
  w.max_write_to_wire_ns = max_wire_ns_.load(std::memory_order_relaxed);
  return w;
}

}  // namespace hc::hw
