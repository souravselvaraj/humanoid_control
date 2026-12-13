// The single boundary between controllers and a robot (simulated or physical). Implementations:
// humanoid_mujoco::MujocoRobotIO (simulation); humanoid_hw (Unitree SDK2) later.
#pragma once

#include "humanoid_common/types.hpp"

#include <string>
#include <vector>

namespace hc::common {

class RobotIO {
 public:
  virtual ~RobotIO() = default;
  // Latest available observation; false if none is available or it is invalid. Never blocks.
  virtual bool read(RobotObservation& observation) = 0;
  // Hands the command to the actuators (subject to the backend's actuation delay). Never blocks.
  virtual void write(const MotorCommand& command) = 0;
  // Joint names in the order used by every joint array exchanged through this interface.
  virtual const std::vector<std::string>& jointNames() const = 0;
};

}  // namespace hc::common
