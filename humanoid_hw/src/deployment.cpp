#include "humanoid_hw/deployment.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <stdexcept>

namespace hc::hw {

namespace {
std::string readAll(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  if (!f) throw std::runtime_error("deployment: cannot read " + path);
  std::stringstream s;
  s << f.rdbuf();
  return s.str();
}
constexpr std::array<std::uint32_t, 64> kRound = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74,
    0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d,
    0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e,
    0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5,
    0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
std::uint32_t rotr(std::uint32_t x, int n) { return (x >> n) | (x << (32 - n)); }
}  // namespace

std::string sha256(const std::string& bytes) {
  std::array<std::uint32_t, 8> h = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
  std::string m = bytes;
  m.push_back(static_cast<char>(0x80));
  while (m.size() % 64 != 56) m.push_back('\0');
  const std::uint64_t bits = 8 * static_cast<std::uint64_t>(bytes.size());
  for (int s = 56; s >= 0; s -= 8) m.push_back(static_cast<char>((bits >> s) & 0xFF));
  for (std::size_t block = 0; block < m.size(); block += 64) {
    std::array<std::uint32_t, 64> w{};
    for (std::size_t i = 0; i < 16; ++i)
      for (std::size_t k = 0; k < 4; ++k) w[i] = (w[i] << 8) | static_cast<unsigned char>(m[block + 4 * i + k]);
    for (std::size_t i = 16; i < 64; ++i)
      w[i] = w[i - 16] + (rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3)) + w[i - 7] + (rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10));
    std::array<std::uint32_t, 8> v = h;
    for (std::size_t i = 0; i < 64; ++i) {
      const std::uint32_t t1 = v[7] + (rotr(v[4], 6) ^ rotr(v[4], 11) ^ rotr(v[4], 25)) + ((v[4] & v[5]) ^ (~v[4] & v[6])) + kRound[i] + w[i];
      const std::uint32_t t2 = (rotr(v[0], 2) ^ rotr(v[0], 13) ^ rotr(v[0], 22)) + ((v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]));
      v = {t1 + t2, v[0], v[1], v[2], v[3] + t1, v[4], v[5], v[6]};
    }
    for (std::size_t i = 0; i < 8; ++i) h[i] += v[i];
  }
  std::string out;
  for (std::uint32_t x : h)
    for (int s = 28; s >= 0; s -= 4) out.push_back("0123456789abcdef"[(x >> s) & 0xF]);
  return out;
}
std::string sha256File(const std::string& path) { return sha256(readAll(path)); }

CertifierSettings certifierSettings(const common::Config& c, const std::vector<std::string>& joints, const Eigen::VectorXd& q_min, const Eigen::VectorXd& q_max,
                                    const Eigen::VectorXd& v_max, const Eigen::VectorXd& effort) {
  CertifierSettings s;
  s.mode_machine = static_cast<std::uint8_t>(c.getInt("certifier.mode_machine"));
  s.max_state_age_s = c.getDouble("certifier.max_state_age");
  s.max_command_age_s = c.getDouble("certifier.max_command_age");
  s.max_command_gap_s = c.getDouble("certifier.max_command_gap");
  s.max_tilt_rad = c.getDouble("certifier.max_tilt");
  s.max_torque_step = c.getDouble("certifier.max_torque_step");
  s.damping_kd = static_cast<float>(c.getDouble("certifier.damping_kd"));
  const double margin = c.getDouble("certifier.position_margin"), velocity = c.getDouble("certifier.max_target_velocity");
  const std::vector<int> slots = slotsOf(joints);
  for (std::size_t j = 0; j < joints.size(); ++j) {
    const auto i = static_cast<Eigen::Index>(j);
    const double torque = c.getDouble("certifier_torque." + joints[j]);  // no default: every joint is decided on
    if (!(torque > 0.0) || torque > effort(i)) throw std::runtime_error("certifier: torque limit of " + joints[j] + " is not within (0, the model's effort limit]");
    s.limits[static_cast<std::size_t>(slots[j])] = {true,
                                                    static_cast<float>(q_min(i) - margin),
                                                    static_cast<float>(q_max(i) + margin),
                                                    static_cast<float>(std::min(velocity, v_max(i))),
                                                    static_cast<float>(torque),
                                                    static_cast<float>(c.getDouble("certifier.kp_max")),
                                                    static_cast<float>(c.getDouble("certifier.kd_max"))};
  }
  return s;
}

Deployment loadDeployment(const std::string& directory, const std::vector<std::string>& joints, const Eigen::VectorXd& q_min, const Eigen::VectorXd& q_max,
                          const Eigen::VectorXd& v_max, const Eigen::VectorXd& effort) {
  namespace fs = std::filesystem;
  Deployment d;
  d.directory = directory;
  const std::string manifest = readAll(directory + "/MANIFEST.sha256");
  d.id = sha256(manifest);
  std::set<std::string> listed;
  std::istringstream lines(manifest);
  std::string line;
  while (std::getline(lines, line)) {
    if (line.empty()) continue;
    if (line.size() < 67 || line.substr(64, 2) != "  ") throw std::runtime_error("deployment: bad manifest line: " + line);
    const std::string file = line.substr(66);
    if (sha256File(directory + "/" + file) != line.substr(0, 64)) throw std::runtime_error("deployment: " + file + " is not the file the manifest lists");
    listed.insert(file);
  }
  for (const char* needed : {"robot.conf", "wbc.conf", "mpc.conf", "certifier.conf"})
    if (!listed.count(needed)) throw std::runtime_error(std::string("deployment: the manifest does not list ") + needed);
  for (const auto& e : fs::directory_iterator(directory)) {
    const std::string name = e.path().filename().string();
    if (name != "MANIFEST.sha256" && name != "README.md" && !listed.count(name)) throw std::runtime_error("deployment: " + name + " is not listed in the manifest");
  }
  d.robot = common::Config::fromFile(directory + "/robot.conf");
  const std::string urdf = d.robot.getString("robot.urdf");
  if (!listed.count(urdf)) throw std::runtime_error("deployment: the manifest does not list the robot model " + urdf);
  d.controller = common::Config::fromFile(directory + "/wbc.conf");
  d.controller.merge(common::Config::fromFile(directory + "/mpc.conf"));
  d.certifier = certifierSettings(common::Config::fromFile(directory + "/certifier.conf"), joints, q_min, q_max, v_max, effort);
  return d;
}

}  // namespace hc::hw
