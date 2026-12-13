// Realtime scheduler (M8): the MPC on a worker thread, triple-buffer handoffs, activation at t0 + delay, the
// control loop paced at 500 Hz of wall time. In the tsan preset the same run checks the handoffs for data
// races (TSan halts on the first report); the functional checks are skipped there (TSan slows the MPC ~10x).
#include "humanoid_common/config.hpp"
#include "humanoid_controllers/mpc_wbc_controller.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mujoco/simulator.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdio>
#include <thread>

using namespace hc;

#if defined(__SANITIZE_THREAD__)
constexpr bool kTsan = true;
#else
constexpr bool kTsan = false;
#endif

TEST(Realtime, MpcWorkerThreadStandsAndWalks) {
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  const model::RobotModel robot(desc + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
  Eigen::VectorXd q0 = robot.standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                   sim_cfg.getDouble("standing.shoulder_roll"));
  const Eigen::VectorXd q_nominal = q0;
  q0(2) += 0.001;
  sim::Simulator sim(desc + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot.model(), robot.limits().effort, sim::SimulatorOptions{});
  sim.reset(q0, Eigen::VectorXd::Zero(29));
  common::Config cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf");
  cfg.merge(common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/mpc.conf"));
  controllers::MpcWbcController ctl(robot, cfg, q_nominal);
  ctl.setScheduler(controllers::MpcScheduler::Realtime);
  ctl.setGait(planning::GaitMode::Walk, 0.1);
  common::RobotState st;
  st.source = common::RobotState::Source::GroundTruth;
  st.valid = true;
  auto g = sim.groundTruth();
  st.q = g.q;
  st.v = g.v;
  ctl.initialize(st);
  common::MotorCommand cmd;
  cmd.resize(23);
  bool fell = false;
  const auto start = std::chrono::steady_clock::now();
  const long n = kTsan ? 1000 : 3000;  // 2 s (TSan) or 6 s
  for (long tick = 0; tick < n; ++tick) {
    std::this_thread::sleep_until(start + std::chrono::microseconds(2000 * tick));  // 500 Hz of wall time
    const double t = 0.002 * static_cast<double>(tick);
    g = sim.groundTruth();
    st.q = g.q;
    st.v = g.v;
    ctl.update(t, st, cmd);
    sim.setCommand(cmd);
    sim.advance(0.002);
    if (sim.groundTruth().q(2) < 0.5) {
      fell = true;
      break;
    }
  }
  const auto& s = ctl.status();
  std::printf("  [realtime%s] fell %d, MPC outputs %ld published %ld, deadline misses %ld, inputs dropped %ld, stale %ld, steps %d\n",
              kTsan ? ", tsan" : "", fell, s.mpc_ticks, s.mpc_published, s.deadline_misses, s.inputs_dropped, s.stale_ticks, s.steps);
  EXPECT_GT(s.mpc_published, 0);
  if (kTsan) return;
  EXPECT_FALSE(fell);
  EXPECT_GE(s.mpc_published, 200);
  EXPECT_LE(s.deadline_misses, 10);  // the cold start and occasional laptop scheduling delays (non-RT kernel)
  EXPECT_EQ(s.stale_ticks, 0);
  EXPECT_GE(s.steps, 3);
}
