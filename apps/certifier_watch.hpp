// The independent command certifier of a deployment (humanoid_hw, no SDK) as an observer in the lockstep simulator: what would
// it have said to each command? It changes nothing. Used to see how often a certifier setting would stop normal operation,
// over many more hours than can be run over DDS in real time.
#pragma once

#include "humanoid_hw/deployment.hpp"
#include "humanoid_hw/wire.hpp"
#include "humanoid_model/robot_model.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace hc::apps {

class CertifierWatch {
 public:
  CertifierWatch(const std::string& deployment, const model::RobotModel& robot)
      : settings_(hw::loadDeployment(deployment, robot.jointNames(), robot.limits().q_min, robot.limits().q_max, robot.limits().v_max, robot.limits().effort).certifier),
        certifier_(settings_), slots_(hw::slotsOf(robot.jointNames())), names_(robot.jointNames()) {}

  void watch(double t, const common::RobotObservation& obs, const common::MotorCommand& cmd) {
    const std::int64_t now = std::llround(1e9 * t) + 1000000000;
    hw::packState(obs, slots_, settings_.mode_machine, state_);
    state_.tick += 1;
    state_.crc = hw::crcOf(state_);
    certifier_.observe(state_, now);
    if (!certifier_.armed()) certifier_.arm(now);
    hw::packCommand(cmd, slots_, settings_.mode_machine, image_);
    image_.crc = hw::crcOf(image_);
    const hw::Certificate c = certifier_.certify(image_, {++seq_, now}, now);
    ++commands_;
    for (int b = 0; b < 16; ++b)
      if (c.faults & (1u << b)) ++faults_[static_cast<std::size_t>(b)];
    if (!c.passed && first_ < 0.0) {
      first_ = t;
      first_faults_ = c.faults;
      first_slot_ = c.slot;
    }
    for (int s = 0; s < hw::kSlots; ++s) {  // per slot: |torque| and |change| as a share of the limit
      const auto k = static_cast<std::size_t>(s);
      if (!settings_.limits[k].used) continue;
      hw::packCommand(cmd, slots_, settings_.mode_machine, image_);
      const auto& m = image_.motor[k];
      const auto& x = state_.motor[k];
      const double tau = static_cast<double>(m.tau) + static_cast<double>(m.kp) * static_cast<double>(m.q - x.q) + static_cast<double>(m.kd) * static_cast<double>(m.dq - x.dq);
      const double limit = static_cast<double>(settings_.limits[k].tau_max);
      torque_[k] = std::max(torque_[k], std::abs(tau) / limit);
      if (commands_ > 1) step_[k] = std::max(step_[k], std::abs(tau - last_[k]) / limit);
      last_[k] = tau;
    }
  }
  void print() const {
    std::printf("certifier (observer): %ld commands, refused", commands_);
    long any = 0;
    for (int b = 0; b < 16; ++b)
      if (faults_[static_cast<std::size_t>(b)] > 0) {
        std::printf(" [%s: %ld]", hw::describeCommandFaults(1u << b).c_str(), faults_[static_cast<std::size_t>(b)]);
        ++any;
      }
    if (any == 0) std::printf(" none");
    else std::printf(" | first at %.3f s: %s, slot %d", first_, hw::describeCommandFaults(first_faults_).c_str(), first_slot_);
    std::printf("\ncertifier peaks (torque/limit, change/limit):");
    for (std::size_t j = 0; j < names_.size(); ++j) {
      const auto k = static_cast<std::size_t>(slots_[j]);
      std::printf(" %s=%.3f,%.3f", names_[j].c_str(), torque_[k], step_[k]);
    }
    std::printf("\n");
  }

 private:
  hw::CertifierSettings settings_;
  hw::CommandCertifier certifier_;
  std::vector<int> slots_;
  std::vector<std::string> names_;
  hw::LowStateImage state_;
  hw::LowCmdImage image_;
  std::uint64_t seq_ = 0;
  long commands_ = 0;
  std::array<long, 16> faults_{};
  std::array<double, hw::kSlots> torque_{}, step_{}, last_{};
  double first_ = -1.0;
  std::uint32_t first_faults_ = 0;
  int first_slot_ = -1;
};

}  // namespace hc::apps
