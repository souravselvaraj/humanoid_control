#include "humanoid_hw/wire.hpp"

#include <cstring>
#include <stdexcept>

namespace hc::hw {

namespace {
constexpr std::array<std::uint32_t, 256> makeTable() {
  std::array<std::uint32_t, 256> t{};
  for (std::uint32_t i = 0; i < 256; ++i) {
    std::uint32_t r = i << 24;
    for (int b = 0; b < 8; ++b) r = (r & 0x80000000u) ? (r << 1) ^ 0x04C11DB7u : r << 1;
    t[i] = r;
  }
  return t;
}
constexpr std::array<std::uint32_t, 256> kTable = makeTable();

struct NamedSlot {
  const char* joint;
  int slot;
};
constexpr NamedSlot kNamed[] = {
    {"left_hip_pitch_joint", 0},       {"left_hip_roll_joint", 1},       {"left_hip_yaw_joint", 2},        {"left_knee_joint", 3},
    {"left_ankle_pitch_joint", 4},     {"left_ankle_roll_joint", 5},     {"right_hip_pitch_joint", 6},     {"right_hip_roll_joint", 7},
    {"right_hip_yaw_joint", 8},        {"right_knee_joint", 9},          {"right_ankle_pitch_joint", 10},  {"right_ankle_roll_joint", 11},
    {"waist_yaw_joint", 12},           {"left_shoulder_pitch_joint", 15}, {"left_shoulder_roll_joint", 16}, {"left_shoulder_yaw_joint", 17},
    {"left_elbow_joint", 18},          {"left_wrist_roll_joint", 19},    {"right_shoulder_pitch_joint", 22}, {"right_shoulder_roll_joint", 23},
    {"right_shoulder_yaw_joint", 24},  {"right_elbow_joint", 25},        {"right_wrist_roll_joint", 26}};
}  // namespace

std::uint32_t crc32Words(const void* data, std::size_t bytes) {
  if (bytes % 4 != 0) throw std::invalid_argument("crc32Words: a multiple of 4 bytes expected");
  const auto* p = static_cast<const unsigned char*>(data);
  std::uint32_t r = 0xFFFFFFFFu;
  for (std::size_t i = 0; i < bytes; i += 4) {
    std::uint32_t w;
    std::memcpy(&w, p + i, 4);
    for (int shift = 24; shift >= 0; shift -= 8) r = (r << 8) ^ kTable[((r >> 24) ^ (w >> shift)) & 0xFFu];
  }
  return r;
}
std::uint32_t crcOf(const LowCmdImage& c) { return crc32Words(&c, offsetof(LowCmdImage, crc)); }
std::uint32_t crcOf(const LowStateImage& s) { return crc32Words(&s, offsetof(LowStateImage, crc)); }

int slotOf(const std::string& joint) {
  for (const NamedSlot& n : kNamed)
    if (joint == n.joint) return n.slot;
  return -1;
}
std::vector<int> slotsOf(const std::vector<std::string>& joints) {
  std::vector<int> out;
  std::array<bool, kSlots> used{};
  for (const std::string& j : joints) {
    const int s = slotOf(j);
    if (s < 0) throw std::invalid_argument("no G1 motor slot for joint " + j);
    if (used[static_cast<std::size_t>(s)]) throw std::invalid_argument("two joints on motor slot " + std::to_string(s));
    used[static_cast<std::size_t>(s)] = true;
    out.push_back(s);
  }
  return out;
}

}  // namespace hc::hw
