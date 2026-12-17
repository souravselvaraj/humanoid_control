// M3: the lockstep MuJoCo plant (humanoid_mujoco::Simulator): determinism, motor-law emulation, delays,
// hardware-equivalent sensors and their conventions, ground-truth contact wrenches, PD standing.
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mujoco/simulator.hpp"

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/multibody/data.hpp>

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <algorithm>
#include <string>
#include <vector>

using namespace hc;
using common::MotorCommand;

namespace {

const std::string kUrdf = std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf";
const std::string kMjcf = std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.xml";

const model::RobotModel& robot() {
  static const model::RobotModel r(kUrdf, model::kAssumedG1Armature);
  return r;
}

std::unique_ptr<sim::Simulator> makeSim(const sim::SimulatorOptions& o) {
  return std::make_unique<sim::Simulator>(kMjcf, HC_G1_MESH_DIR, robot().model(), robot().limits().effort, o);
}

// Standing configuration with the soles 1 mm above the floor (settles onto the spheres).
Eigen::VectorXd standing() {
  Eigen::VectorXd q = robot().standingConfiguration();
  q(2) += 0.001;
  return q;
}

// Joint PD hold of q_des: a test fixture, not a balance controller. kp = 300 N m/rad on every joint: a
// stiff posture is statically stable only if the chain's toppling stiffness about the ankles exceeds
// m g h_CoM ~ 315 N x 0.68 m ~ 214 N m/rad (kp 150 everywhere falls). kd = 5 N m s/rad: with armature
// 0.01 kg m^2 the explicit damping number kd dt / I <= 0.5 at dt = 1 ms.
MotorCommand pdHold(const Eigen::VectorXd& q) {
  MotorCommand c;
  c.resize(23);
  c.q_des = q.tail(23);
  c.kp.setConstant(300.0);
  c.kd.setConstant(5.0);
  return c;
}

std::string readFile(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>()};
}

}  // namespace

TEST(Simulator, IdenticalSeedsGiveBitwiseIdenticalLogsAndObservations) {
  sim::SimulatorOptions o;
  o.noise_q = 1e-4;
  o.noise_dq = 1e-3;
  o.noise_gyro = 5e-4;
  o.noise_accel = 1e-2;
  o.noise_orientation = 1e-3;
  o.command_delay = 0.004;
  o.observation_delay = 0.002;
  o.seed = 7;
  std::vector<std::string> logs;
  std::vector<std::vector<double>> obs;
  for (int run = 0; run < 2; ++run) {
    auto s = makeSim(o);
    s->reset(standing(), Eigen::VectorXd::Zero(29));
    const std::string path = std::string(::testing::TempDir()) + "/hc_det_" + std::to_string(run) + ".bin";
    s->openLog(path, 5);
    obs.emplace_back();
    for (int k = 0; k < 1000; ++k) {  // 1 s; the command depends on the (noisy) observation
      const auto ob = s->observe();
      MotorCommand c = pdHold(standing());
      c.tau_ff = -0.1 * ob.joints.dq;
      s->setCommand(c);
      s->advance(0.002);
      for (int j = 0; j < 23; ++j) obs.back().push_back(ob.joints.q(j) + ob.imu.gyro(j % 3));
    }
    s->closeLog();
    logs.push_back(readFile(path));
  }
  ASSERT_EQ(logs[0].size(), 12u + 400u * 8u * 31u);  // header + 2000 steps / 5 records of (t, qpos[30])
  EXPECT_TRUE(logs[0] == logs[1]) << "logs differ";
  EXPECT_TRUE(obs[0] == obs[1]) << "observations differ";
}

TEST(Simulator, MotorLawIsAppliedAndClampedEveryStep) {
  sim::SimulatorOptions o;
  auto s = makeSim(o);
  s->reset(standing(), Eigen::VectorXd::Zero(29));
  MotorCommand c = pdHold(standing());
  c.q_des.array() += 0.05;
  c.tau_ff(0) = 1e4;   // far above the effort limit: must be clamped
  c.tau_ff(1) = -1e4;  // and in the negative direction
  s->setCommand(c);
  s->step();
  const auto ob = s->observe();  // sampled at the start of the step, with the torque applied over it
  Eigen::VectorXd expected;
  common::motorTorque(c, ob.joints.q, ob.joints.dq, robot().limits().effort, expected);
  EXPECT_LE((ob.joints.tau - expected).cwiseAbs().maxCoeff(), 1e-12);
  EXPECT_DOUBLE_EQ(ob.joints.tau(0), robot().limits().effort(0));
  EXPECT_DOUBLE_EQ(ob.joints.tau(1), -robot().limits().effort(1));
  for (int j = 0; j < 23; ++j) EXPECT_DOUBLE_EQ(s->data().ctrl[s->stateMap().mjActuator(j)], expected(j));
}

TEST(Simulator, CommandAndObservationDelaysAreExact) {
  sim::SimulatorOptions o;
  o.command_delay = 0.010;
  o.observation_delay = 0.005;
  auto s = makeSim(o);
  s->reset(standing(), Eigen::VectorXd::Zero(29));
  MotorCommand c;
  c.resize(23);
  c.tau_ff(3) = 5.0;
  s->setCommand(c);  // at t = 0, takes effect at t = 0.010
  int first_step = -1;
  for (int k = 0; k < 20; ++k) {
    if (first_step < 0 && s->data().ctrl[s->stateMap().mjActuator(3)] != 0.0) first_step = k;  // ctrl of the previous step
    s->step();
  }
  // ctrl is written in step k when t_k = k * dt >= 0.010, i.e. k = 10; it is visible after that step.
  EXPECT_EQ(first_step, 11);
  // Observations: the newest sample is stamped t - dt; the delayed one t - dt - 0.005.
  const auto ob = s->observe();
  EXPECT_EQ(ob.t_ns, std::llround((s->time() - 0.001 - 0.005) * 1e9));
}

TEST(Simulator, ImuAndJointObservationsFollowTheDocumentedConventions) {
  sim::SimulatorOptions o;  // no noise: also checks that MuJoCo 3.17 adds none of the MJCF noise="..."
  auto s = makeSim(o);
  Eigen::VectorXd q = standing(), v = Eigen::VectorXd::Zero(29);
  q.segment<4>(3) = Eigen::Quaterniond(Eigen::AngleAxisd(0.3, Eigen::Vector3d(0.2, 1.0, 0.1).normalized())).coeffs();  // xyzw
  q(2) += 0.5;  // in the air
  v.segment<3>(3) << 0.4, -0.7, 0.2;
  v.tail(23).setConstant(0.3);
  s->reset(q, v);
  s->step();
  const auto ob = s->observe();  // the state at t = 0
  // Quaternion (w, x, y, z) of the IMU frame = base orientation (the pelvis IMU site is not rotated).
  const Eigen::Vector4d expect(q(6), q(3), q(4), q(5));
  EXPECT_LE(std::min((ob.imu.quat_wxyz - expect).norm(), (ob.imu.quat_wxyz + expect).norm()), 1e-12);
  EXPECT_LE((ob.imu.gyro - v.segment<3>(3)).norm(), 1e-12);  // body angular velocity, IMU frame
  EXPECT_LE((ob.joints.q - q.tail(23)).norm(), 1e-12);
  EXPECT_LE((ob.joints.dq - v.tail(23)).norm(), 1e-12);
  // Free fall with zero torque: the accelerometer reads (near) zero specific force, not g. The residual is
  // the centripetal/Euler acceleration of the offset IMU site plus joint-reaction effects (bounded check).
  EXPECT_LE(ob.imu.accel.norm(), 2.0);
  // At rest on the ground: +g along the IMU's up axis.
  auto r = makeSim(o);
  r->reset(standing(), Eigen::VectorXd::Zero(29));
  for (int k = 0; k < 1500; ++k) {
    r->setCommand(pdHold(standing()));
    r->step();
  }
  const auto ob2 = r->observe();
  const Eigen::Quaterniond qb(ob2.imu.quat_wxyz(0), ob2.imu.quat_wxyz(1), ob2.imu.quat_wxyz(2), ob2.imu.quat_wxyz(3));
  const Eigen::Vector3d up_in_imu = qb.toRotationMatrix().transpose() * Eigen::Vector3d::UnitZ();
  EXPECT_LE((ob2.imu.accel - 9.81 * up_in_imu).norm(), 0.1);
}

TEST(Simulator, PdStandingHoldsAndFootWrenchesCarryTheWeight) {
  sim::SimulatorOptions o;
  auto s = makeSim(o);
  const Eigen::VectorXd q0 = standing();
  s->reset(q0, Eigen::VectorXd::Zero(29));
  std::printf("  [plant] %s\n", s->describe().c_str());
  for (int k = 0; k < 2500; ++k) {  // 5 s at 500 Hz command rate
    s->setCommand(pdHold(q0));
    s->advance(0.002);
  }
  const auto g = s->groundTruth();
  const Eigen::Quaterniond qb(g.q(6), g.q(3), g.q(4), g.q(5));
  const double tilt = std::acos(std::clamp((qb.toRotationMatrix() * Eigen::Vector3d::UnitZ()).z(), -1.0, 1.0));
  const double fz = g.foot_wrench[0](2) + g.foot_wrench[1](2);
  const double mg = robot().mass() * 9.81;
  std::printf("  [pd standing] after 5 s: base height %.4f m (start %.4f), tilt %.4f rad, base speed %.2e m/s; foot normal "
              "forces %.1f + %.1f N (m g = %.1f N), contacts %d + %d\n", g.q(2), q0(2), tilt, g.v.head<3>().norm(),
              g.foot_wrench[0](2), g.foot_wrench[1](2), mg, g.foot_contacts[0], g.foot_contacts[1]);
  EXPECT_GT(g.q(2), q0(2) - 0.05);
  EXPECT_LT(tilt, 0.1);
  EXPECT_LT(g.v.head<3>().norm(), 1e-2);
  EXPECT_NEAR(fz, mg, 0.01 * mg);  // static: the ground carries the weight (checks the force sign)
  // Static moment balance about the CoM (checks the wrench torques and the sole reference points):
  // sum_i [(p_sole,i - c) x f_i + tau_i] = 0 at rest (the gravity moment about the CoM vanishes).
  pinocchio::Data pd(robot().model());
  pinocchio::framesForwardKinematics(robot().model(), pd, g.q);
  const Eigen::Vector3d c = pinocchio::centerOfMass(robot().model(), pd, g.q);
  Eigen::Vector3d moment = Eigen::Vector3d::Zero();
  for (int i = 0; i < 2; ++i) {
    const auto sole = robot().soleFrame(i == 0 ? model::Side::Left : model::Side::Right);
    moment += (pd.oMf[sole].translation() - c).cross(Eigen::Vector3d(g.foot_wrench[i].head<3>())) + g.foot_wrench[i].tail<3>();
  }
  std::printf("  [pd standing] net ground moment about the CoM %.3f N m (|f| %.1f N, lever ~0.7 m)\n", moment.norm(), fz);
  EXPECT_LE(moment.norm(), 0.01 * mg * 0.7);  // 1 % of the weight's moment arm scale; residual motion
  EXPECT_EQ(g.foot_contacts[0], 4);
  EXPECT_EQ(g.foot_contacts[1], 4);
}

TEST(Simulator, ResetRestartsTimeAndReproducesTheTrajectory) {
  sim::SimulatorOptions o;
  o.noise_q = 1e-3;  // with noise: reset must also restart the noise sequence
  o.noise_gyro = 1e-2;
  auto s = makeSim(o);
  std::vector<double> first;
  for (int run = 0; run < 2; ++run) {
    s->reset(standing(), Eigen::VectorXd::Zero(29));
    EXPECT_EQ(s->time(), 0.0);
    EXPECT_EQ(s->steps(), 0);
    for (int k = 0; k < 200; ++k) {
      MotorCommand c = pdHold(standing());
      c.tau_ff = -0.5 * s->observe().joints.dq;  // closes the loop through the noisy observation
      s->setCommand(c);
      s->advance(0.002);
    }
    EXPECT_NEAR(s->time(), 0.4, 1e-12);  // 400 steps of exactly 1 ms
    EXPECT_EQ(s->steps(), 400);
    const auto g = s->groundTruth();
    if (run == 0) first.assign(g.q.data(), g.q.data() + g.q.size());
    else EXPECT_TRUE(std::equal(first.begin(), first.end(), g.q.data())) << "reset did not reproduce the trajectory";
  }
}

TEST(Simulator, ExternalWrenchChangesMomentumByItsImpulse) {
  // Floating robot, zero torque, no contact: d(m v_G)/dt = m g + F exactly, so over T the CoM velocity
  // changes by (g + F/m) T. The pelvis force acts at the pelvis CoM (MuJoCo xfrc_applied semantics).
  sim::SimulatorOptions o;
  auto s = makeSim(o);
  Eigen::VectorXd q = standing();
  q(2) += 1.0;
  s->reset(q, Eigen::VectorXd::Zero(29));
  Eigen::Matrix<double, 6, 1> w;
  w << 40.0, -25.0, 10.0, 0.0, 0.0, 0.0;
  s->setExternalWrench("pelvis", w);
  const int steps = 100;
  for (int k = 0; k < steps; ++k) s->step();
  mjData& d = const_cast<mjData&>(s->data());
  mj_subtreeVel(&s->model(), &d);
  const double m = s->model().body_subtreemass[1], T = steps * s->model().opt.timestep;
  const Eigen::Vector3d vg(d.subtree_linvel[3], d.subtree_linvel[4], d.subtree_linvel[5]);
  const Eigen::Vector3d expect = (Eigen::Vector3d(0, 0, -9.81) + w.head<3>() / m) * T;
  std::printf("  [disturbance] CoM velocity after %.2f s: (%.4f, %.4f, %.4f), expected (%.4f, %.4f, %.4f)\n", T, vg.x(), vg.y(), vg.z(),
              expect.x(), expect.y(), expect.z());
  // Semi-implicit Euler with velocity sampled one step behind: agreement to one step's worth.
  EXPECT_LE((vg - expect).norm(), (9.81 + w.head<3>().norm() / m) * s->model().opt.timestep * 1.01);
  s->setExternalWrench("pelvis", Eigen::Matrix<double, 6, 1>::Zero());
  EXPECT_THROW(s->setExternalWrench("no_such_body", w), std::runtime_error);
}

TEST(Simulator, PlantOverridesAreAppliedByJointName) {
  sim::SimulatorOptions o;
  o.joint_damping = 0.7;
  o.armature = 0.02;  // deliberate plant/model mismatch (robustness experiments)
  o.friction = 0.4;
  auto s = makeSim(o);
  for (int j = 0; j < 23; ++j) {
    EXPECT_EQ(s->model().dof_damping[s->stateMap().mjDof(j)], 0.7);
    EXPECT_EQ(s->model().dof_armature[s->stateMap().mjDof(j)], 0.02);
  }
  for (int i = 0; i < 6; ++i) EXPECT_EQ(s->model().dof_armature[i], 0.0);
  EXPECT_EQ(s->model().geom_friction[3 * mj_name2id(&s->model(), mjOBJ_GEOM, "floor")], 0.4);
  // Default: the plant takes the controllers' armature (D-025).
  auto d = makeSim(sim::SimulatorOptions{});
  EXPECT_EQ(d->model().dof_armature[d->stateMap().mjDof(5)], model::kAssumedG1Armature);
}

TEST(Simulator, RobotIoAdapterReadsObservationsAndWritesCommands) {
  sim::SimulatorOptions o;
  auto s = makeSim(o);
  s->reset(standing(), Eigen::VectorXd::Zero(29));
  sim::MujocoRobotIO io(*s);
  common::RobotIO& robot_io = io;  // controllers see only the interface
  ASSERT_EQ(robot_io.jointNames().size(), 23u);
  EXPECT_EQ(robot_io.jointNames()[3], robot().jointNames()[3]);
  MotorCommand c;
  c.resize(23);
  c.tau_ff(5) = 2.5;
  robot_io.write(c);
  s->step();
  common::RobotObservation ob;
  ASSERT_TRUE(robot_io.read(ob));
  EXPECT_EQ(ob.joints.tau(5), 2.5);
  EXPECT_EQ(ob.joints.q.size(), 23);
}

// Robustness options (review finding 9, D-046): the plant's torque limit, per-link mass draws and constant sensor
// biases are applied as documented and are a deterministic function of the seed.
TEST(Simulator, PlantMismatchAndSensorBiasesFollowTheSeed) {
  sim::SimulatorOptions o;
  o.torque_scale = 0.8;
  auto s = makeSim(o);
  s->reset(standing(), Eigen::VectorXd::Zero(29));
  MotorCommand c;
  c.resize(23);
  c.tau_ff(0) = 1e4;  // saturates
  s->setCommand(c);
  s->advance(0.002);
  EXPECT_NEAR(s->observe().joints.tau(0), 0.8 * robot().limits().effort(0), 1e-9);
  // Biases: constant, drawn from the seed (two simulators with the same seed agree; another seed differs).
  sim::SimulatorOptions b;
  b.bias_q = 0.01;
  b.bias_gyro = 0.01;
  b.link_mass_noise = 0.1;
  b.seed = 3;
  auto s1 = makeSim(b), s2 = makeSim(b);
  b.seed = 4;
  auto s3 = makeSim(b);
  auto ref = makeSim(sim::SimulatorOptions{});
  for (auto* x : {s1.get(), s2.get(), s3.get(), ref.get()}) x->reset(standing(), Eigen::VectorXd::Zero(29));
  const Eigen::VectorXd dq1 = s1->observe().joints.q - ref->observe().joints.q, dq2 = s2->observe().joints.q - ref->observe().joints.q,
                        dq3 = s3->observe().joints.q - ref->observe().joints.q;
  EXPECT_GT(dq1.norm(), 1e-3);
  EXPECT_LT((dq1 - dq2).norm(), 1e-15);  // same seed: same bias
  EXPECT_GT((dq1 - dq3).norm(), 1e-3);   // another seed: another bias
  EXPECT_NE(s1->describe(), "");
  // Per-link mass draw: every body scaled by max(0.5, 1 + 0.1 N(0,1)), the same for the same seed.
  double changed = 0.0;
  for (int body = 1; body < ref->model().nbody; ++body) {
    const double f = s1->model().body_mass[body] / ref->model().body_mass[body];
    EXPECT_GE(f, 0.5 - 1e-12);
    EXPECT_DOUBLE_EQ(s1->model().body_mass[body], s2->model().body_mass[body]);
    changed = std::max(changed, std::abs(f - 1.0));
  }
  EXPECT_GT(changed, 0.01);
}

// IMU biases (D-046) are constant offsets applied once per sample: biased minus unbiased observation of the same
// motion is the same vector (gyro, accelerometer) or the same body-frame rotation (orientation) at every sample.
TEST(Simulator, ImuBiasesAreConstantAndAppliedOnce) {
  sim::SimulatorOptions b;
  b.bias_gyro = 0.01;
  b.bias_accel = 0.1;
  b.bias_orientation = 0.01;
  b.seed = 5;
  auto biased = makeSim(b);
  sim::SimulatorOptions u;
  u.seed = 5;
  auto plain = makeSim(u);
  for (auto* x : {biased.get(), plain.get()}) {
    x->reset(standing(), Eigen::VectorXd::Zero(29));
    x->setCommand(pdHold(standing()));
  }
  Eigen::Vector3d dg0, da0;
  Eigen::Quaterniond dr0;
  for (int k = 0; k < 4; ++k) {
    biased->advance(0.05);
    plain->advance(0.05);
    const auto& ob = biased->observe();
    const auto& op = plain->observe();
    const Eigen::Vector3d dg = ob.imu.gyro - op.imu.gyro, da = ob.imu.accel - op.imu.accel;
    const Eigen::Quaterniond qb(ob.imu.quat_wxyz(0), ob.imu.quat_wxyz(1), ob.imu.quat_wxyz(2), ob.imu.quat_wxyz(3));
    const Eigen::Quaterniond qp(op.imu.quat_wxyz(0), op.imu.quat_wxyz(1), op.imu.quat_wxyz(2), op.imu.quat_wxyz(3));
    const Eigen::Quaterniond dr = qp.conjugate() * qb;  // body-frame bias rotation
    if (k == 0) {
      dg0 = dg;
      da0 = da;
      dr0 = dr;
      EXPECT_GT(dg.norm(), 1e-3);
      EXPECT_GT(da.norm(), 1e-2);
      EXPECT_GT(dr.angularDistance(Eigen::Quaterniond::Identity()), 1e-3);
    } else {
      EXPECT_LT((dg - dg0).norm(), 1e-12);  // the motion is identical: biases do not affect the physics
      EXPECT_LT((da - da0).norm(), 1e-12);
      EXPECT_LT(dr.angularDistance(dr0), 1e-9);
    }
    EXPECT_LT((biased->groundTruth().q - plain->groundTruth().q).norm(), 1e-12);
  }
}

// Fixed bias offsets (D-047) add to the drawn biases without changing the draws: with zero standard deviations the
// biases in effect are exactly the offsets, and the observation differs from the unbiased one by them.
TEST(Simulator, FixedBiasOffsetsAreAppliedExactly) {
  sim::SimulatorOptions b;
  b.seed = 7;
  b.bias_gyro_offset = Eigen::Vector3d(0.0, 0.005, 0.0);
  b.bias_accel_offset = Eigen::Vector3d(0.05, 0.0, 0.0);
  b.bias_orientation_offset = Eigen::Vector3d(0.01, 0.0, 0.0);
  auto biased = makeSim(b);
  sim::SimulatorOptions u;
  u.seed = 7;
  auto plain = makeSim(u);
  EXPECT_EQ(biased->biasGyro(), b.bias_gyro_offset);
  EXPECT_EQ(biased->biasAccel(), b.bias_accel_offset);
  EXPECT_EQ(biased->biasOrientation(), b.bias_orientation_offset);
  for (auto* x : {biased.get(), plain.get()}) {
    x->reset(standing(), Eigen::VectorXd::Zero(29));
    x->setCommand(pdHold(standing()));
    x->advance(0.05);
  }
  const auto& ob = biased->observe();
  const auto& op = plain->observe();
  EXPECT_LT((ob.imu.gyro - op.imu.gyro - b.bias_gyro_offset).norm(), 1e-12);
  EXPECT_LT((ob.imu.accel - op.imu.accel - b.bias_accel_offset).norm(), 1e-12);
  const Eigen::Quaterniond qb(ob.imu.quat_wxyz(0), ob.imu.quat_wxyz(1), ob.imu.quat_wxyz(2), ob.imu.quat_wxyz(3));
  const Eigen::Quaterniond qp(op.imu.quat_wxyz(0), op.imu.quat_wxyz(1), op.imu.quat_wxyz(2), op.imu.quat_wxyz(3));
  const Eigen::AngleAxisd dr(qp.conjugate() * qb);  // body-frame bias rotation
  EXPECT_LT((dr.angle() * dr.axis() - b.bias_orientation_offset).norm(), 1e-9);
  // A drawn bias plus an offset: the draw is unchanged by the offset.
  sim::SimulatorOptions d = b;
  d.bias_gyro = 0.01;
  sim::SimulatorOptions d0 = u;
  d0.bias_gyro = 0.01;
  EXPECT_LT((makeSim(d)->biasGyro() - makeSim(d0)->biasGyro() - b.bias_gyro_offset).norm(), 1e-15);
}

// D-057: time-varying IMU biases. With walk densities set, the gyro and accelerometer biases random-walk from their drawn
// values (per-axis spread ~ density sqrt(t) over many seeds), reproducibly per seed; a reset restores the drawn values; with
// the densities at zero the biases stay constant (and every other noise sequence is unchanged, checked elsewhere bitwise).
TEST(Simulator, BiasRandomWalkFollowsItsDensityAndTheSeed) {
  const double walk_g = 1e-3, walk_a = 1e-2, T = 1.0;
  double sg = 0.0, sa = 0.0;
  int n = 0;
  for (std::uint64_t seed = 1; seed <= 12; ++seed) {
    sim::SimulatorOptions o;
    o.seed = seed;
    o.bias_gyro = 0.002;
    o.bias_gyro_walk = walk_g;
    o.bias_accel_walk = walk_a;
    auto s = makeSim(o);
    s->reset(standing(), Eigen::VectorXd::Zero(29));
    const Eigen::Vector3d g0 = s->biasGyro(), a0 = s->biasAccel();
    s->setCommand(pdHold(standing()));
    s->advance(T);
    const Eigen::Vector3d dg = s->biasGyro() - g0, da = s->biasAccel() - a0;
    sg += dg.squaredNorm();
    sa += da.squaredNorm();
    n += 3;
    // Reproducible per seed, and reset restores the drawn biases.
    auto s2 = makeSim(o);
    s2->reset(standing(), Eigen::VectorXd::Zero(29));
    s2->setCommand(pdHold(standing()));
    s2->advance(T);
    EXPECT_EQ(s2->biasGyro(), s->biasGyro());
    s->reset(standing(), Eigen::VectorXd::Zero(29));
    EXPECT_EQ(s->biasGyro(), g0);
    EXPECT_EQ(s->biasAccel(), a0);
  }
  const double std_g = std::sqrt(sg / n), std_a = std::sqrt(sa / n);
  std::printf("  [bias walk] after %.1f s: gyro spread %.2e (expected %.2e), accel %.2e (expected %.2e)\n", T, std_g, walk_g * std::sqrt(T), std_a,
              walk_a * std::sqrt(T));
  EXPECT_NEAR(std_g, walk_g * std::sqrt(T), 0.35 * walk_g * std::sqrt(T));  // 36 samples: ~12 % sampling error
  EXPECT_NEAR(std_a, walk_a * std::sqrt(T), 0.35 * walk_a * std::sqrt(T));
  sim::SimulatorOptions c;
  c.seed = 3;
  c.bias_gyro = 0.002;
  auto s = makeSim(c);
  s->reset(standing(), Eigen::VectorXd::Zero(29));
  const Eigen::Vector3d g0 = s->biasGyro();
  s->setCommand(pdHold(standing()));
  s->advance(0.5);
  EXPECT_EQ(s->biasGyro(), g0);  // no walk: constant
}

// The physical robot's IMU as recorded on 2026-12-16: the raw triads are rotated against the quaternion's frame, and their
// noise is filtered (correlated over a few ms) at the given standard deviation.
TEST(Simulator, ImuFrameOffsetAndFilteredNoise) {
  sim::SimulatorOptions o;
  o.seed = 6;
  auto plain = makeSim(o);
  o.imu_rotation_offset = Eigen::Vector3d(-0.016, -0.0085, 0.0);
  auto rotated = makeSim(o);
  Eigen::VectorXd v = Eigen::VectorXd::Zero(29);
  v.segment<3>(3) << 0.3, -0.2, 0.5;  // the base turns
  for (auto* x : {plain.get(), rotated.get()}) {
    x->reset(standing(), v);
    for (int i = 0; i < 20; ++i) x->step();
  }
  const auto &a = plain->observe(), &b = rotated->observe();
  EXPECT_EQ((a.imu.quat_wxyz - b.imu.quat_wxyz).norm(), 0.0);  // the same motion and the same quaternion
  const Eigen::Matrix3d R = Eigen::AngleAxisd(o.imu_rotation_offset.norm(), o.imu_rotation_offset.normalized()).toRotationMatrix();
  EXPECT_LT((R * b.imu.gyro - a.imu.gyro).norm(), 1e-12);
  EXPECT_LT((R * b.imu.accel - a.imu.accel).norm(), 1e-12);
  EXPECT_GT((b.imu.gyro - a.imu.gyro).norm(), 1e-3);
  // The measured sign: upright, the accelerometer's vertical minus the quaternion's is (+8.5, -16) mrad in base axes.
  const Eigen::Vector3d up = R.transpose() * Eigen::Vector3d::UnitZ();
  EXPECT_NEAR(up.x(), 0.0085, 1e-4);
  EXPECT_NEAR(up.y(), -0.0160, 1e-4);

  sim::SimulatorOptions w;
  w.seed = 7;
  w.noise_gyro = 0.01;
  w.noise_accel = 0.1;
  w.imu_noise_window = 3;
  auto noisy = makeSim(w), clean = makeSim(sim::SimulatorOptions{});
  for (auto* x : {noisy.get(), clean.get()}) x->reset(standing(), Eigen::VectorXd::Zero(29));
  const int n = 4000;
  double s0 = 0, s1 = 0, s3 = 0, a0 = 0, e1 = 0, e2 = 0, e3 = 0;
  for (int i = 0; i < n; ++i) {  // noise never feeds back without a controller: both move alike
    noisy->step();
    clean->step();
    const double e = noisy->observe().imu.gyro(0) - clean->observe().imu.gyro(0), f = noisy->observe().imu.accel(1) - clean->observe().imu.accel(1);
    s0 += e * e, s1 += e * e1, s3 += e * e3, a0 += f * f;
    e3 = e2, e2 = e1, e1 = e;
  }
  EXPECT_NEAR(std::sqrt(s0 / n), 0.01, 0.0008);
  EXPECT_NEAR(std::sqrt(a0 / n), 0.1, 0.008);
  EXPECT_NEAR(s1 / s0, 2.0 / 3.0, 0.06);
  EXPECT_NEAR(s3 / s0, 0.0, 0.08);
  sim::SimulatorOptions d;
  d.bias_q = 0.01;
  d.seed = 8;
  auto without = makeSim(d);
  d.bias_dq = 0.003;
  auto with = makeSim(d);
  for (auto* x : {without.get(), with.get()}) {
    x->reset(standing(), Eigen::VectorXd::Zero(29));
    x->step();
  }
  const Eigen::VectorXd offset = with->observe().joints.dq - without->observe().joints.dq;
  with->step();
  without->step();
  EXPECT_LT((with->observe().joints.dq - without->observe().joints.dq - offset).norm(), 1e-12);  // constant
  EXPECT_NEAR(std::sqrt(offset.squaredNorm() / 23.0), 0.003, 0.0015);
  EXPECT_EQ((with->observe().joints.q - without->observe().joints.q).norm(), 0.0);               // and no other draw moves
  // fixed joint offsets (D-073): exactly on the named joint, on top of the seed's draws, which do not change
  sim::SimulatorOptions z;
  z.bias_q = 0.003;
  z.seed = 9;
  auto drawn = makeSim(z);
  z.bias_q_offset = Eigen::VectorXd::Zero(23);
  z.bias_q_offset(4) = 0.010;  // left ankle pitch
  auto shifted = makeSim(z);
  for (auto* x : {drawn.get(), shifted.get()}) x->reset(standing(), Eigen::VectorXd::Zero(29));
  Eigen::VectorXd expected = Eigen::VectorXd::Zero(23);
  expected(4) = 0.010;
  EXPECT_LT((shifted->observe().joints.q - drawn->observe().joints.q - expected).norm(), 1e-15);
  z.bias_q_offset = Eigen::VectorXd::Zero(5);
  EXPECT_THROW(makeSim(z), std::invalid_argument);
  w.imu_noise_window = 0;
  EXPECT_THROW(makeSim(w), std::invalid_argument);
}
