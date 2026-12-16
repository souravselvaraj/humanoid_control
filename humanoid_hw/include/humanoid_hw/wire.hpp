// Byte images of the two messages exchanged with a Unitree G1 (hg IDL, SDK2 @21d0a3b), their checksum and the motor slots.
// No SDK, no DDS, no network: everything here is testable offline.
//
// The robot's checksum runs over the memory of the C++ message, padding included. The SDK's message classes leave that
// padding uninitialized, so a checksum taken over them (as in the SDK's examples) depends on stack contents. These images
// name every padding byte and zero it, as Unitree's Python SDK does; the message is copied field by field. Sizes are checked
// against the SDK's types at compile time, field offsets in test_hw_dds, checksums against the Python SDK in test_hw_wire.
#pragma once

#include "humanoid_common/types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <type_traits>
#include <vector>

namespace hc::hw {

constexpr int kSlots = 35;

struct MotorCmdImage {
  std::uint8_t mode = 0;  // 1: enabled, 0: disabled
  std::uint8_t pad[3] = {0, 0, 0};
  float q = 0, dq = 0, tau = 0, kp = 0, kd = 0;
  std::uint32_t reserve = 0;
};
struct LowCmdImage {
  std::uint8_t mode_pr = 0;       // ankle mode: 0 = PR (serial pitch/roll), 1 = AB (parallel)
  std::uint8_t mode_machine = 0;  // echo of LowState.mode_machine
  std::uint8_t pad[2] = {0, 0};
  std::array<MotorCmdImage, kSlots> motor{};
  std::array<std::uint32_t, 4> reserve{};
  std::uint32_t crc = 0;
};

struct ImuImage {
  std::array<float, 4> quaternion{};  // (w, x, y, z)
  std::array<float, 3> gyroscope{}, accelerometer{}, rpy{};
  std::int16_t temperature = 0;
  std::uint8_t pad[2] = {0, 0};
};
struct MotorStateImage {
  std::uint8_t mode = 0;
  std::uint8_t pad[3] = {0, 0, 0};
  float q = 0, dq = 0, ddq = 0, tau_est = 0;
  std::array<std::int16_t, 2> temperature{};
  float vol = 0;
  std::array<std::uint32_t, 2> sensor{};
  std::uint32_t motorstate = 0;  // nonzero: a motor fault code
  std::array<std::uint32_t, 4> reserve{};
};
struct LowStateImage {
  std::array<std::uint32_t, 2> version{};
  std::uint8_t mode_pr = 0, mode_machine = 0;
  std::uint8_t pad[2] = {0, 0};
  std::uint32_t tick = 0;
  ImuImage imu;
  std::array<MotorStateImage, kSlots> motor{};
  std::array<std::uint8_t, 40> wireless_remote{};
  std::array<std::uint32_t, 4> reserve{};
  std::uint32_t crc = 0;
};
static_assert(sizeof(MotorCmdImage) == 28 && sizeof(LowCmdImage) == 1004 && offsetof(LowCmdImage, crc) == 1000);
static_assert(sizeof(ImuImage) == 56 && sizeof(MotorStateImage) == 56 && sizeof(LowStateImage) == 2092 && offsetof(LowStateImage, crc) == 2088);
static_assert(std::is_trivially_copyable_v<LowCmdImage> && std::is_trivially_copyable_v<LowStateImage>);

// CRC-32, polynomial 0x04C11DB7, most significant bit first, initial value 0xFFFFFFFF, no final inversion, over 32-bit words
// taken as the CPU reads them (little-endian). Table driven; written from that description, not from the SDK's code.
std::uint32_t crc32Words(const void* data, std::size_t bytes);  // bytes: a multiple of 4
std::uint32_t crcOf(const LowCmdImage& c);    // over everything before the crc field
std::uint32_t crcOf(const LowStateImage& s);

// Motor slots of the 23-DoF G1 (SDK2 enum names; slots 13, 14, 20, 21, 27, 28 do not exist on it, 29-34 are unused).
// Keyed by the URDF's joint names; -1: not a 23-DoF joint.
int slotOf(const std::string& joint);
// Slot of each joint in the given (model) order; throws if a joint has no slot or two share one.
std::vector<int> slotsOf(const std::vector<std::string>& joints);

// Controller command -> message: the joints' slots enabled, PR ankle mode, everything else zero. No checksum yet. No
// allocation.
void packCommand(const common::MotorCommand& command, const std::vector<int>& slots, std::uint8_t mode_machine, LowCmdImage& out);
// The robot's side, for simulated robots: message -> motor command (a slot not enabled gives zero gains and torque), and
// measurement -> message (mode_pr 0, every joint's motor enabled; tick, versions, reserve and checksum are the caller's).
void unpackCommand(const LowCmdImage& image, const std::vector<int>& slots, common::MotorCommand& out);
void packState(const common::RobotObservation& measured, const std::vector<int>& slots, std::uint8_t mode_machine, LowStateImage& out);

// LowState.mode_machine values known from the SDK examples and unitree_mujoco (not yet read from the robot).
constexpr std::uint8_t kModeMachine23DofRev10 = 4;  // g1_23dof_rev_1_0: this project's model
constexpr std::uint8_t kModeMachine23DofOld = 1;

}  // namespace hc::hw
