// What the numbers in the messages mean (M12): simulated robot -> LowState image -> StateReceiver, and MotorCommand -> LowCmd
// image -> simulated motors, checked joint by joint against Pinocchio. No DDS. This ties the interface to the model's
// conventions (joint directions, zero offsets, torque signs, the motor law, IMU frames); whether the physical robot follows
// the same ones is exactly what read-only observation has to show.
#include "humanoid_hw/state_receiver.hpp"
#include "humanoid_hw/wire.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mujoco/simulator.hpp"

#include <pinocchio/algorithm/aba.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <random>
#include <string>

using namespace hc;

namespace {
const model::RobotModel& robot() {
  static const model::RobotModel r(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  return r;
}
struct Chain {
  Chain()
      : sim(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot().model(), robot().limits().effort, sim::SimulatorOptions{}),
        receiver(robot().jointNames(), robot().limits().q_min, robot().limits().q_max), slots(hw::slotsOf(robot().jointNames())) {
    cmd.resize(23);
    received.resize(23);
  }
  common::RobotObservation read() {
    hw::packState(sim.observe(), slots, hw::kModeMachine23DofRev10, state);
    state.tick = ++tick;
    state.crc = hw::crcOf(state);
    common::RobotObservation o;
    EXPECT_EQ(receiver.receive(state, 1000000LL * tick, o), 0u) << hw::describeStateFaults(receiver.receive(state, 1000000LL * tick, o));
    return o;
  }
  void write() {
    hw::LowCmdImage image;
    hw::packCommand(cmd, slots, hw::kModeMachine23DofRev10, image);
    hw::unpackCommand(image, slots, received);
    sim.setCommand(received);
  }
  sim::Simulator sim;
  hw::StateReceiver receiver;
  std::vector<int> slots;
  hw::LowStateImage state;
  std::uint32_t tick = 0;
  common::MotorCommand cmd, received;
};
// Falling freely, so that only the joint torques act besides gravity.
Eigen::VectorXd inTheAir(const Eigen::VectorXd& joints) {
  Eigen::VectorXd q = robot().standingConfiguration();
  q(2) = 3.0;
  q.tail(23) = joints;
  return q;
}
}  // namespace

TEST(HwSemantics, EveryJointReadsAsTheModelsJointOfThatName) {
  Chain c;
  std::mt19937 rng(5);
  std::uniform_real_distribution<double> u(0.2, 0.8);
  Eigen::VectorXd joints(23);
  for (int j = 0; j < 23; ++j) joints(j) = robot().limits().q_min(j) + u(rng) * (robot().limits().q_max(j) - robot().limits().q_min(j));
  Eigen::VectorXd v = Eigen::VectorXd::Zero(29);
  for (int j = 0; j < 23; ++j) v(6 + j) = 0.1 + 0.01 * j;
  const Eigen::VectorXd q = inTheAir(joints);
  c.sim.reset(q, v);
  const common::RobotObservation o = c.read();
  EXPECT_LE((o.joints.q - joints).cwiseAbs().maxCoeff(), 1e-6);
  EXPECT_LE((o.joints.dq - v.tail(23)).cwiseAbs().maxCoeff(), 1e-6);
}

// A torque on one joint alone, through the command message, accelerates the joints as Pinocchio's forward dynamics says, and
// the same torque is reported back with the same sign.
TEST(HwSemantics, EveryTorqueActsAsInTheModel) {
  Chain c;
  pinocchio::Data data(robot().model());
  const Eigen::VectorXd q = inTheAir(robot().standingConfiguration().tail(23)), v = Eigen::VectorXd::Zero(29);
  double worst = 0.0;
  for (int j = 0; j < 23; ++j) {
    const double torque = (j % 2 ? -1.0 : 1.0) * 0.1 * robot().limits().effort(j);
    c.sim.reset(q, v);
    c.cmd.tau_ff.setZero();
    c.cmd.tau_ff(j) = torque;
    c.write();
    c.sim.step();
    c.sim.step();  // sensing adds one physics step: this one shows the velocities after the first
    const common::RobotObservation o = c.read();
    Eigen::VectorXd tau = Eigen::VectorXd::Zero(29);
    tau(6 + j) = torque;
    const Eigen::VectorXd a = pinocchio::aba(robot().model(), data, q, v, tau);
    const Eigen::VectorXd measured = o.joints.dq / c.sim.model().opt.timestep;  // from rest, one semi-implicit Euler step
    const double error = (measured - a.tail(23)).norm() / a.tail(23).norm();
    worst = std::max(worst, error);
    EXPECT_LE(error, 0.01) << robot().jointNames()[static_cast<std::size_t>(j)];
    EXPECT_GT(measured(j) * torque, 0.0);
    EXPECT_NEAR(o.joints.tau(j), torque, 1e-4 * std::abs(torque));
  }
  std::printf("  [semantics] one torque at a time against forward dynamics: largest relative error %.2e\n", worst);
}

// tau = tau_ff + kp (q* - q) + kd (dq* - dq), per joint; a slot that is not enabled gives nothing.
TEST(HwSemantics, TheMotorLawIsTheCommandsMeaning) {
  Chain c;
  Eigen::VectorXd v = Eigen::VectorXd::Zero(29);
  v.tail(23).setLinSpaced(-0.4, 0.5);
  const Eigen::VectorXd q = inTheAir(robot().standingConfiguration().tail(23));
  c.sim.reset(q, v);
  c.cmd.q_des = q.tail(23) + Eigen::VectorXd::LinSpaced(23, 0.05, -0.04);
  c.cmd.dq_des.setConstant(0.1);
  c.cmd.kp.setConstant(20.0);
  c.cmd.kd.setConstant(1.5);
  c.cmd.tau_ff.setLinSpaced(-0.5, 0.5);
  const Eigen::VectorXd expected =
      c.cmd.tau_ff + 20.0 * (c.cmd.q_des - q.tail(23)) + 1.5 * (Eigen::VectorXd::Constant(23, 0.1) - Eigen::VectorXd(v.tail(23)));
  c.write();
  c.sim.step();
  EXPECT_LE((c.read().joints.tau - expected).cwiseAbs().maxCoeff(), 1e-5);
  hw::LowCmdImage image;
  hw::packCommand(c.cmd, c.slots, 4, image);
  for (auto& m : image.motor) m.mode = 0;
  hw::unpackCommand(image, c.slots, c.received);
  EXPECT_EQ(c.received.kp.norm() + c.received.kd.norm() + c.received.tau_ff.norm(), 0.0);
}

// Quaternion (w, x, y, z) of the base in the world; gyro in base axes; the accelerometer measures specific force.
TEST(HwSemantics, ImuConventions) {
  Chain c;
  const Eigen::Quaterniond R = Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(-0.1, Eigen::Vector3d::UnitX());
  Eigen::VectorXd q = inTheAir(robot().standingConfiguration().tail(23));
  q.segment<4>(3) << R.x(), R.y(), R.z(), R.w();
  Eigen::VectorXd v = Eigen::VectorXd::Zero(29);
  v.segment<3>(3) << 0.1, -0.2, 0.3;  // base axes
  c.sim.reset(q, v);
  common::RobotObservation o = c.read();
  EXPECT_LE((o.imu.quat_wxyz - Eigen::Vector4d(R.w(), R.x(), R.y(), R.z())).norm(), 1e-6);
  EXPECT_LE((o.imu.gyro - Eigen::Vector3d(0.1, -0.2, 0.3)).norm(), 1e-6);
  // Standing on the floor, held by stiff joints: +g along the world's up, seen from the base.
  q = robot().standingConfiguration();
  c.sim.reset(q, Eigen::VectorXd::Zero(29));
  c.cmd.q_des = q.tail(23);
  c.cmd.dq_des.setZero();
  c.cmd.tau_ff.setZero();
  c.cmd.kp.setConstant(300.0);
  c.cmd.kd.setConstant(5.0);
  c.write();
  for (int k = 0; k < 600; ++k) c.sim.step();
  o = c.read();
  const Eigen::Quaterniond Q(o.imu.quat_wxyz(0), o.imu.quat_wxyz(1), o.imu.quat_wxyz(2), o.imu.quat_wxyz(3));
  EXPECT_LE((Q * o.imu.accel - Eigen::Vector3d(0, 0, 9.81)).norm(), 0.3);
}
