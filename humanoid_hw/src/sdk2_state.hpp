// Field-by-field copies between the SDK's LowState and its explicit image (private to the DDS libraries). Nothing here knows
// of motor commands: the read-only observer includes this file and not sdk2_command.hpp.
#pragma once

#include "humanoid_hw/wire.hpp"

#include <unitree/idl/hg/LowState_.hpp>

namespace hc::hw {

using SdkLowState = unitree_hg::msg::dds_::LowState_;
// The firmware's checksum is defined on this memory layout; another SDK version that changes it must not compile silently.
static_assert(sizeof(SdkLowState) == sizeof(LowStateImage) && sizeof(unitree_hg::msg::dds_::MotorState_) == sizeof(MotorStateImage) &&
              sizeof(unitree_hg::msg::dds_::IMUState_) == sizeof(ImuImage));

inline void toImage(const SdkLowState& s, LowStateImage& o) {
  o.version = s.version();
  o.mode_pr = s.mode_pr();
  o.mode_machine = s.mode_machine();
  o.tick = s.tick();
  o.imu.quaternion = s.imu_state().quaternion();
  o.imu.gyroscope = s.imu_state().gyroscope();
  o.imu.accelerometer = s.imu_state().accelerometer();
  o.imu.rpy = s.imu_state().rpy();
  o.imu.temperature = s.imu_state().temperature();
  for (std::size_t i = 0; i < kSlots; ++i) {
    const auto& m = s.motor_state()[i];
    auto& x = o.motor[i];
    x.mode = m.mode();
    x.q = m.q();
    x.dq = m.dq();
    x.ddq = m.ddq();
    x.tau_est = m.tau_est();
    x.temperature = m.temperature();
    x.vol = m.vol();
    x.sensor = m.sensor();
    x.motorstate = m.motorstate();
    x.reserve = m.reserve();
  }
  o.wireless_remote = s.wireless_remote();
  o.reserve = s.reserve();
  o.crc = s.crc();
}
inline void toSdk(const LowStateImage& s, SdkLowState& o) {
  o.version(s.version);
  o.mode_pr(s.mode_pr);
  o.mode_machine(s.mode_machine);
  o.tick(s.tick);
  auto& u = o.imu_state();
  u.quaternion(s.imu.quaternion);
  u.gyroscope(s.imu.gyroscope);
  u.accelerometer(s.imu.accelerometer);
  u.rpy(s.imu.rpy);
  u.temperature(s.imu.temperature);
  for (std::size_t i = 0; i < kSlots; ++i) {
    const auto& m = s.motor[i];
    auto& x = o.motor_state()[i];
    x.mode(m.mode);
    x.q(m.q);
    x.dq(m.dq);
    x.ddq(m.ddq);
    x.tau_est(m.tau_est);
    x.temperature(m.temperature);
    x.vol(m.vol);
    x.sensor(m.sensor);
    x.motorstate(m.motorstate);
    x.reserve(m.reserve);
  }
  o.wireless_remote(s.wireless_remote);
  o.reserve(s.reserve);
  o.crc(s.crc);
}

}  // namespace hc::hw
