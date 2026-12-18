// TEST ONLY (scripts/stage2a_matrix.py, D-073): pushes forbidden commands through the stage-2a sender, between valid damping
// commands, against the simulated robot on loopback. The simulated robot's witness log must show damping and nothing else.
//   stage2a_probe --config stage2a_damping.conf [--domain 77] [--seconds 3]
#include "humanoid_hw/low_state_observer.hpp"
#include "humanoid_hw/ownership_dds.hpp"
#include "humanoid_model/robot_model.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>

using namespace hc;

int main(int argc, char** argv) try {
  std::string config;
  int domain = 77;
  double seconds = 3.0;
  for (int i = 1; i + 1 < argc; i += 2) {
    const std::string a = argv[i];
    if (a == "--config") config = argv[i + 1];
    else if (a == "--domain") domain = std::stoi(argv[i + 1]);
    else if (a == "--seconds") seconds = std::stod(argv[i + 1]);
  }
  const model::RobotModel robot(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf");
  const hw::DampingSettings s = hw::loadDampingSettings(config, robot.jointNames());
  hw::DampingSender sender(domain, "lo", s);
  const hw::LowCmdImage good = hw::dampingImage(s);
  const auto knee = static_cast<std::size_t>(hw::slotOf("left_knee_joint"));
  const char* kinds[] = {"kp", "tau", "dq", "kd above its value", "kd zero", "kd negative", "kd NaN", "unused slot", "header", "ankle mode", "reserved", "mode 0", "bad checksum"};
  long tried = 0;
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
  for (int i = 0; std::chrono::steady_clock::now() < end; ++i) {
    hw::LowCmdImage bad = good;
    const int kind = i % 13;
    switch (kind) {
      case 0: bad.motor[knee].kp = 20.0f; break;
      case 1: bad.motor[knee].tau = 5.0f; break;
      case 2: bad.motor[knee].dq = 1.0f; break;
      case 3: bad.motor[knee].kd = 2.5f; break;
      case 4: bad.motor[knee].kd = 0.0f; break;
      case 5: bad.motor[knee].kd = -1.0f; break;
      case 6: bad.motor[knee].kd = std::nanf(""); break;
      case 7: bad.motor[14].kd = 1.0f; bad.motor[14].mode = 1; break;
      case 8: bad.mode_machine = 1; break;
      case 9: bad.mode_pr = 1; break;
      case 10: bad.reserve[0] = 7; break;
      case 11: bad.motor[knee].mode = 0; break;
      case 12: break;
    }
    bad.crc = hw::crcOf(bad);
    if (kind == 12) bad.crc ^= 1u;
    ++tried;
    if (sender.send(bad, hw::monotonicNs()) == 0) std::printf("SENT a forbidden command (%s)\n", kinds[kind]);
    sender.send(good, hw::monotonicNs());
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  std::printf("probe: forbidden commands tried %ld, refused %ld; damping commands sent %ld\n", tried, sender.refused(), sender.sent());
  return sender.refused() == tried ? 0 : 3;
} catch (const std::exception& e) {
  std::fprintf(stderr, "%s: %s\n", argv[0], e.what());
  return 1;
}
