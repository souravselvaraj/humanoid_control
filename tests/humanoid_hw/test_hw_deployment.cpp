// The frozen deployment configuration: checksums, and that nothing can differ from the manifest unnoticed.
#include "humanoid_hw/deployment.hpp"
#include "humanoid_model/robot_model.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>

using namespace hc;
namespace fs = std::filesystem;

namespace {
const model::RobotModel& robot() {
  static const model::RobotModel r(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  return r;
}
hw::Deployment load(const std::string& dir) {
  const auto& l = robot().limits();
  return hw::loadDeployment(dir, robot().jointNames(), l.q_min, l.q_max, l.v_max, l.effort);
}
void write(const fs::path& p, const std::string& text) { std::ofstream(p) << text; }
std::string certifierText(double knee) {
  std::string s = "[certifier]\nmode_machine = 4\nmax_state_age = 0.01\nmax_command_age = 0.01\nmax_command_gap = 0.02\nmax_tilt = 0.5\nmax_torque_step = 0.5\n"
                  "damping_kd = 2\nposition_margin = 0.05\nmax_target_velocity = 10\nkp_max = 300\nkd_max = 5\n[certifier_torque]\n";
  for (int j = 0; j < 23; ++j) {
    const std::string& name = robot().jointNames()[static_cast<std::size_t>(j)];
    s += name + " = " + std::to_string(name == "left_knee_joint" ? knee : 0.5 * robot().limits().effort(j)) + "\n";
  }
  return s;
}
class HwDeployment : public ::testing::Test {
 protected:
  void SetUp() override {
    dir_ = fs::temp_directory_path() / ("hc_deployment_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()) + "_" +
                                        ::testing::UnitTest::GetInstance()->current_test_info()->name());
    fs::remove_all(dir_);
    fs::create_directories(dir_);
    write(dir_ / "robot.conf", "[robot]\nurdf = model.urdf\narmature = 0.01\n");
    write(dir_ / "model.urdf", "<robot/>");
    write(dir_ / "wbc.conf", "[wbc]\nmode = weighted\nmu = 0.6\n");
    write(dir_ / "mpc.conf", "[mpc]\niterations = 1\n[wbc]\nmu = 0.5\n");
    write(dir_ / "certifier.conf", certifierText(60.0));
    seal();
  }
  void TearDown() override { fs::remove_all(dir_); }
  void seal() {
    std::string m;
    for (const char* f : {"robot.conf", "wbc.conf", "mpc.conf", "certifier.conf", "model.urdf"}) m += hw::sha256File((dir_ / f).string()) + "  " + f + "\n";
    write(dir_ / "MANIFEST.sha256", m);
  }
  fs::path dir_;
};
}  // namespace

TEST(Sha256, PublishedVectors) {  // FIPS 180-4 examples
  EXPECT_EQ(hw::sha256(""), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  EXPECT_EQ(hw::sha256("abc"), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  EXPECT_EQ(hw::sha256("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"), "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
  EXPECT_EQ(hw::sha256(std::string(1000000, 'a')), "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
}

TEST_F(HwDeployment, LoadsWhatTheManifestLists) {
  const hw::Deployment d = load(dir_.string());
  EXPECT_EQ(d.id, hw::sha256File((dir_ / "MANIFEST.sha256").string()));
  EXPECT_EQ(d.controller.getDouble("wbc.mu"), 0.5);  // mpc.conf over wbc.conf
  EXPECT_EQ(d.certifier.limits[3].tau_max, 60.0f);   // left knee: slot 3
  EXPECT_FALSE(d.certifier.limits[13].used);
}
TEST_F(HwDeployment, RefusesAnythingThatDiffers) {
  write(dir_ / "mpc.conf", "[mpc]\niterations = 2\n");
  EXPECT_THROW(load(dir_.string()), std::runtime_error);  // changed
  SetUp();
  write(dir_ / "model.urdf", "<robot />");
  EXPECT_THROW(load(dir_.string()), std::runtime_error);  // the robot model too
  SetUp();
  fs::remove(dir_ / "wbc.conf");
  EXPECT_THROW(load(dir_.string()), std::runtime_error);  // missing
  SetUp();
  write(dir_ / "local.conf", "[mpc]\niterations = 2\n");
  EXPECT_THROW(load(dir_.string()), std::runtime_error);  // not listed
  SetUp();
  write(dir_ / "certifier.conf", certifierText(500.0));  // above the model's limit, with a valid manifest
  seal();
  EXPECT_THROW(load(dir_.string()), std::runtime_error);
  SetUp();
  EXPECT_NO_THROW(load(dir_.string()));
}

// The committed deployment is the one that was frozen, and it is the conservative baseline: nothing experimental is on.
TEST(HwDeploymentFiles, LaptopV1IsFrozenAndConservative) {
  const hw::Deployment d = load(std::string(HC_G1_DESCRIPTION_DIR) + "/../deployment/laptop_v1");
  std::printf("  [deployment] laptop_v1: id %s\n", d.id.c_str());
  const common::Config& c = d.controller;
  EXPECT_EQ(c.getString("wbc.mode"), "weighted");
  EXPECT_EQ(c.getInt("mpc.iterations"), 1);
  EXPECT_EQ(c.getInt("mpc.threads"), 1);
  EXPECT_EQ(c.getInt("mpc.adaptive_iterations"), 0);
  EXPECT_EQ(c.getString("mpc.integrator"), "euler");
  for (const char* off : {"mpc.qp_warm_start", "mpc.interpolate_inputs", "mpc.foothold_input_reference", "mpc.track_com", "gait.responsive_footholds"})
    EXPECT_FALSE(c.getBool(off)) << off;
  EXPECT_LE(d.robot.getDouble("task.max_vx"), 0.1);
  for (int j = 0; j < 23; ++j) EXPECT_LE(d.certifier.limits[static_cast<std::size_t>(hw::slotOf(robot().jointNames()[static_cast<std::size_t>(j)]))].tau_max, robot().limits().effort(j));
}
