// Field-by-field copies between the SDK's LowCmd and its explicit image (private to the command library).
#pragma once

#include "humanoid_hw/wire.hpp"

#include <unitree/idl/hg/LowCmd_.hpp>

namespace hc::hw {

using SdkLowCmd = unitree_hg::msg::dds_::LowCmd_;
static_assert(sizeof(SdkLowCmd) == sizeof(LowCmdImage) && sizeof(unitree_hg::msg::dds_::MotorCmd_) == sizeof(MotorCmdImage));

inline void toImage(const SdkLowCmd& s, LowCmdImage& o) {
  o.mode_pr = s.mode_pr();
  o.mode_machine = s.mode_machine();
  for (std::size_t i = 0; i < kSlots; ++i) {
    const auto& m = s.motor_cmd()[i];
    auto& x = o.motor[i];
    x.mode = m.mode();
    x.q = m.q();
    x.dq = m.dq();
    x.tau = m.tau();
    x.kp = m.kp();
    x.kd = m.kd();
    x.reserve = m.reserve();
  }
  o.reserve = s.reserve();
  o.crc = s.crc();
}
inline void toSdk(const LowCmdImage& s, SdkLowCmd& o) {
  o.mode_pr(s.mode_pr);
  o.mode_machine(s.mode_machine);
  for (std::size_t i = 0; i < kSlots; ++i) {
    const auto& m = s.motor[i];
    auto& x = o.motor_cmd()[i];
    x.mode(m.mode);
    x.q(m.q);
    x.dq(m.dq);
    x.tau(m.tau);
    x.kp(m.kp);
    x.kd(m.kd);
    x.reserve(m.reserve);
  }
  o.reserve(s.reserve);
  o.crc(s.crc);
}

}  // namespace hc::hw
