// M2: independent Pinocchio (URDF) vs MuJoCo (MJCF) agreement for the G1 rev_1_0 model.
// Both files are byte-identical to upstream (humanoid_examples/humanoid_g1/description/SOURCE.md); they
// are compared through their public APIs only, mapped by joint/body NAME (StateMap), at 1000 seeded
// random states. Every quantity's worst disagreement is printed; the tolerances are justified in
// docs/BENCHMARKS.md ("M2 model agreement") from the MJCF's printed precision.
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mujoco/mujoco_model.hpp"
#include "humanoid_mujoco/state_map.hpp"

#include <gtest/gtest.h>
#include <pinocchio/algorithm/aba.hpp>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/data.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace hc;
using Eigen::Matrix3d;
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;

namespace {

const std::string kUrdf = std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf";
const std::string kMjcf = std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.xml";
constexpr int kSamples = 1000;

// Worst absolute error and worst error relative to the magnitude, |a - b| / max(|a|, |b|, floor).
struct Worst {
  double abs = 0.0, rel = 0.0;
  void add(double err, double mag, double floor) {
    abs = std::max(abs, err);
    rel = std::max(rel, err / std::max(mag, floor));
  }
};

struct Fixture {
  model::RobotModel robot{kUrdf};
  sim::MjModelPtr m = sim::loadModel(kMjcf, HC_G1_MESH_DIR);
  sim::MjDataPtr d{mj_makeData(m.get())};
  sim::StateMap map{*m, robot.model()};
  pinocchio::Data pd{robot.model()};
  std::mt19937_64 rng{20261213};

  // Random state: base anywhere with a uniformly random orientation, joints uniform within the URDF
  // limits, velocities of physically plausible size (base 0.5 m/s, 1 rad/s; joints 2 rad/s).
  void randomState(VectorXd& q, VectorXd& v) {
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    std::normal_distribution<double> n(0.0, 1.0);
    q.resize(30);
    v.resize(29);
    q.head<3>() << u(rng), u(rng), 0.75 + 0.25 * u(rng);
    Eigen::Vector4d c(n(rng), n(rng), n(rng), n(rng));
    c.normalize();
    q.segment<4>(3) = c;  // (x, y, z, w), uniform on SO(3)
    const auto& L = robot.limits();
    for (int j = 0; j < 23; ++j) q(7 + j) = L.q_min(j) + 0.5 * (u(rng) + 1.0) * (L.q_max(j) - L.q_min(j));
    for (int i = 0; i < 3; ++i) v(i) = 0.5 * n(rng);
    for (int i = 3; i < 6; ++i) v(i) = n(rng);
    for (int j = 0; j < 23; ++j) v(6 + j) = 2.0 * n(rng);
  }
  void setMujoco(const VectorXd& q, const VectorXd& v) {
    map.toMujoco(q, v, d->qpos, d->qvel);
    mj_forward(m.get(), d.get());
  }
  // Pinocchio joint index of a MuJoCo body (its single joint; the free root maps to joint 1).
  pinocchio::JointIndex pinJointOfBody(int b) const {
    const int jnt = m->body_jntadr[b];
    if (m->body_jntnum[b] != 1) return 0;
    if (m->jnt_type[jnt] == mjJNT_FREE) return 1;
    return robot.model().getJointId(mj_id2name(m.get(), mjOBJ_JOINT, jnt));
  }
};

Matrix3d mjMat(const mjtNum* x) { return Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(x); }

}  // namespace

// ---- joint and frame mappings, limits ---------------------------------------------------------------
TEST(ModelAgreement, JointsActuatorsAndBodiesMapOneToOneByName) {
  Fixture f;
  EXPECT_EQ(f.m->nu, 23);
  EXPECT_EQ(f.m->nbody, 25);  // world + 24 moving bodies
  // Every MuJoCo body (except the world) carries exactly one joint that exists in Pinocchio.
  for (int b = 1; b < f.m->nbody; ++b) EXPECT_NE(f.pinJointOfBody(b), 0u) << mj_id2name(f.m.get(), mjOBJ_BODY, b);
  // The actuator of each joint has the joint's name (MJCF convention) and a unit gear.
  bool same_order = true;
  for (int j = 0; j < 23; ++j) {
    EXPECT_STREQ(mj_id2name(f.m.get(), mjOBJ_ACTUATOR, f.map.mjActuator(j)), f.map.jointNames()[static_cast<std::size_t>(j)].c_str());
    EXPECT_EQ(f.m->actuator_gear[6 * f.map.mjActuator(j)], 1.0);
    same_order = same_order && f.map.mjQpos(j) == 7 + j && f.map.mjActuator(j) == j;
  }
  std::printf("  [mapping] MuJoCo joint/actuator order equals the Pinocchio order: %s\n", same_order ? "yes" : "NO (permuted)");
}

TEST(ModelAgreement, JointLimitsAndEffortLimitsAgree) {
  Fixture f;
  const auto& L = f.robot.limits();
  double qerr = 0.0, eerr = 0.0;
  for (int j = 0; j < 23; ++j) {
    const int mj = f.map.mjJoint(j);
    EXPECT_TRUE(f.m->jnt_limited[mj]);
    qerr = std::max({qerr, std::abs(f.m->jnt_range[2 * mj] - L.q_min(j)), std::abs(f.m->jnt_range[2 * mj + 1] - L.q_max(j))});
    eerr = std::max({eerr, std::abs(f.m->jnt_actfrcrange[2 * mj] + L.effort(j)), std::abs(f.m->jnt_actfrcrange[2 * mj + 1] - L.effort(j))});
  }
  std::printf("  [limits] max |range_MJCF - limit_URDF| %.2e rad, max |actfrcrange - effort| %.2e N m; "
              "MJCF has no joint velocity limits (URDF velocity limits are the only source)\n", qerr, eerr);
  EXPECT_LE(qerr, 1e-5);   // measured 2.05e-6 rad: MJCF ranges printed to 4-5 decimals (0.5236 vs pi/6)
  EXPECT_LE(eerr, 1e-12);
}

TEST(ModelAgreement, ConvertersRoundTripAndMatchMujocoIntegration) {
  Fixture f;
  double rt = 0.0, conv = 0.0;
  VectorXd q, v, q2, v2, qp(30);
  for (int s = 0; s < kSamples; ++s) {
    f.randomState(q, v);
    f.map.toMujoco(q, v, f.d->qpos, f.d->qvel);
    f.map.toPinocchio(f.d->qpos, f.d->qvel, q2, v2);
    rt = std::max({rt, (q - q2).lpNorm<Eigen::Infinity>(), (v - v2).lpNorm<Eigen::Infinity>()});
    // Independent check of the velocity convention: MuJoCo's own position integration over a short
    // step versus Pinocchio's, both from the same (q, v) (first-order agreement, dt = 1e-6 s).
    const double dt = 1e-6;
    for (int i = 0; i < 30; ++i) qp(i) = f.d->qpos[i];
    mj_integratePos(f.m.get(), qp.data(), f.d->qvel, dt);
    const VectorXd qpin = pinocchio::integrate(f.robot.model(), q, v * dt);
    VectorXd zero = VectorXd::Zero(29), qmj, vdummy;
    f.map.toPinocchio(qp.data(), zero.data(), qmj, vdummy);
    VectorXd diff(29);
    diff = pinocchio::difference(f.robot.model(), qpin, qmj);
    conv = std::max(conv, diff.lpNorm<Eigen::Infinity>() / dt);  // velocity-equivalent mismatch
  }
  std::printf("  [converters] round trip %.2e; integration mismatch %.2e (rate units, O(dt) expected)\n", rt, conv);
  EXPECT_LE(rt, 1e-14);
  EXPECT_LE(conv, 1e-5);
}

// ---- kinematics, inertia, CoM, mass matrix, bias, momentum ---------------------------------------------
TEST(ModelAgreement, KinematicsInertiaDynamicsAndMomentum) {
  Fixture f;
  const pinocchio::Model& pm = f.robot.model();
  Worst pos, rot, axis, mass, com_b, inertia_b, com, M, bias, grav, hlin, hang;
  double mtot_err = std::abs(pinocchio::computeTotalMass(pm) - [&] {
    double s = 0;
    for (int b = 1; b < f.m->nbody; ++b) s += f.m->body_mass[b];
    return s;
  }());
  // Per-body inertial parameters in the body frame (Pinocchio: URDF link + merged fixed links).
  // Known, explained discrepancy (BENCHMARKS.md "M2 model agreement"): the URDF fixes the 1 g
  // pelvis_contour_link to the pelvis, so Pinocchio's merged pelvis is 3.814 kg; the upstream MJCF has
  // pelvis 3.813 kg and puts the 1 g on torso_link (7.818 kg vs Pinocchio 6.78 + 1.036 + 0.001).
  for (int b = 1; b < f.m->nbody; ++b) {
    const pinocchio::Inertia& I = pm.inertias[f.pinJointOfBody(b)];
    const std::string name = mj_id2name(f.m.get(), mjOBJ_BODY, b);
    const double dm = I.mass() - f.m->body_mass[b];
    const double dc = (I.lever() - Vector3d(f.m->body_ipos[3 * b], f.m->body_ipos[3 * b + 1], f.m->body_ipos[3 * b + 2])).norm();
    const Eigen::Quaterniond iq(f.m->body_iquat[4 * b], f.m->body_iquat[4 * b + 1], f.m->body_iquat[4 * b + 2], f.m->body_iquat[4 * b + 3]);
    const Matrix3d Ri = iq.normalized().toRotationMatrix();
    const Matrix3d Imj = Ri * Vector3d(f.m->body_inertia[3 * b], f.m->body_inertia[3 * b + 1], f.m->body_inertia[3 * b + 2]).asDiagonal() * Ri.transpose();
    const double di = (Imj - I.inertia().matrix()).norm() / Imj.norm();
    if (std::abs(dm) > 1e-6 || dc > 1e-6 || di > 1e-5)
      std::printf("  [inertia] body %-28s mass Pinocchio %.6f MuJoCo %.6f (diff %+.2e kg), CoM diff %.2e m, inertia rel diff %.2e\n",
                  name.c_str(), I.mass(), f.m->body_mass[b], dm, dc, di);
    const double expected_dm = name == "pelvis" ? 1e-3 : name == "torso_link" ? -1e-3 : 0.0;
    const bool moved = expected_dm != 0.0;
    EXPECT_NEAR(dm, expected_dm, 2e-6) << name;
    EXPECT_LE(dc, moved ? 5e-5 : 2e-6) << name;    // 1 g moved over ~0.2 m in 3.8-7.8 kg: <= 3e-5 m
    EXPECT_LE(di, moved ? 1e-3 : 2e-5) << name;   // principal axes printed to 6 digits
  }
  VectorXd q, v;
  MatrixXd Mmj(29, 29), Mpin(29, 29);
  for (int s = 0; s < kSamples; ++s) {
    f.randomState(q, v);
    f.setMujoco(q, v);
    pinocchio::forwardKinematics(pm, f.pd, q, v);
    pinocchio::computeJointJacobians(pm, f.pd, q);
    // Body frames, joint axes (world), per-body inertial parameters (world).
    for (int b = 1; b < f.m->nbody; ++b) {
      const auto jid = f.pinJointOfBody(b);
      const pinocchio::SE3& X = f.pd.oMi[jid];
      const Vector3d xp(f.d->xpos[3 * b], f.d->xpos[3 * b + 1], f.d->xpos[3 * b + 2]);
      pos.add((X.translation() - xp).norm(), 1.0, 1.0);
      const Matrix3d Rb = mjMat(&f.d->xmat[9 * b]);
      rot.add((Rb.transpose() * X.rotation() - Matrix3d::Identity()).norm(), 1.0, 1.0);
      if (jid >= 2) {
        const int jnt = f.m->body_jntadr[b];
        const Vector3d ax_mj(f.d->xaxis[3 * jnt], f.d->xaxis[3 * jnt + 1], f.d->xaxis[3 * jnt + 2]);
        const Vector3d ax_pin = f.pd.J.block<3, 1>(3, pm.joints[jid].idx_v());
        axis.add((ax_mj - ax_pin).norm(), 1.0, 1.0);
      }
      const pinocchio::Inertia& I = pm.inertias[jid];
      mass.add(std::abs(I.mass() - f.m->body_mass[b]), f.m->body_mass[b], 1e-3);
      const Vector3d cmj(f.d->xipos[3 * b], f.d->xipos[3 * b + 1], f.d->xipos[3 * b + 2]);
      com_b.add((X.act(I.lever()) - cmj).norm(), 1.0, 1.0);
      const Matrix3d Rin = mjMat(&f.d->ximat[9 * b]);
      const Matrix3d Imj = Rin * Vector3d(f.m->body_inertia[3 * b], f.m->body_inertia[3 * b + 1], f.m->body_inertia[3 * b + 2]).asDiagonal() * Rin.transpose();
      const Matrix3d Ipin = X.rotation() * I.inertia().matrix() * X.rotation().transpose();
      inertia_b.add((Imj - Ipin).norm(), Imj.norm(), 1e-6);
    }
    // Whole-body CoM.
    const Vector3d c = pinocchio::centerOfMass(pm, f.pd, q);
    com.add((c - Vector3d(f.d->subtree_com[3], f.d->subtree_com[4], f.d->subtree_com[5])).norm(), 1.0, 1.0);
    // Mass matrix: M_pin = T^T M_mj T.
    std::vector<mjtNum> dense(29 * 29);
    mj_fullM(f.m.get(), f.d.get(), dense.data());
    Mmj = Eigen::Map<Eigen::Matrix<double, 29, 29, Eigen::RowMajor>>(dense.data());
    pinocchio::crba(pm, f.pd, q);
    Mpin = f.pd.M;
    Mpin.triangularView<Eigen::StrictlyLower>() = Mpin.transpose().triangularView<Eigen::StrictlyLower>();
    const MatrixXd T = f.map.velocityMap(q);
    const MatrixXd Mt = T.transpose() * Mmj * T;
    M.add((Mt - Mpin).cwiseAbs().maxCoeff(), Mpin.cwiseAbs().maxCoeff(), 1e-6);
    // Bias forces: b_pin = T^T (c_mj + M_mj Tdot v), Tdot v = [R (w x v_B); 0; 0].
    VectorXd tdv = VectorXd::Zero(29);
    tdv.head<3>() = T.topLeftCorner<3, 3>() * v.segment<3>(3).cross(v.head<3>());
    const VectorXd cmj = Eigen::Map<const VectorXd>(f.d->qfrc_bias, 29);
    const VectorXd bt = T.transpose() * (cmj + Mmj * tdv);
    const VectorXd bp = pinocchio::nonLinearEffects(pm, f.pd, q, v);
    bias.add((bt - bp).lpNorm<Eigen::Infinity>(), bp.lpNorm<Eigen::Infinity>(), 1.0);
    // Centroidal momentum (MuJoCo: subtree CoM velocity and angular momentum about the subtree CoM).
    mj_subtreeVel(f.m.get(), f.d.get());
    const pinocchio::Force hg = pinocchio::computeCentroidalMomentum(pm, f.pd, q, v);
    const double mt = f.m->body_subtreemass[1];
    const Vector3d hl = mt * Vector3d(f.d->subtree_linvel[3], f.d->subtree_linvel[4], f.d->subtree_linvel[5]);
    const Vector3d ha(f.d->subtree_angmom[3], f.d->subtree_angmom[4], f.d->subtree_angmom[5]);
    hlin.add((hg.linear() - hl).norm(), hl.norm(), 1.0);
    hang.add((hg.angular() - ha).norm(), ha.norm(), 1.0);
    // Generalized gravity (v = 0).
    VectorXd vz = VectorXd::Zero(29);
    f.setMujoco(q, vz);
    const VectorXd gt = T.transpose() * Eigen::Map<const VectorXd>(f.d->qfrc_bias, 29);
    const VectorXd gp = pinocchio::computeGeneralizedGravity(pm, f.pd, q);
    grav.add((gt - gp).lpNorm<Eigen::Infinity>(), gp.lpNorm<Eigen::Infinity>(), 1.0);
  }
  std::printf("  [inertia] total mass |dm| %.2e kg; per body: mass abs %.2e kg rel %.2e, CoM %.2e m, inertia rel %.2e\n", mtot_err,
              mass.abs, mass.rel, com_b.abs, inertia_b.rel);
  std::printf("  [kinematics] body origins %.2e m, body rotations %.2e, joint axes %.2e; whole-body CoM %.2e m\n", pos.abs, rot.abs,
              axis.abs, com.abs);
  std::printf("  [dynamics] M: abs %.2e rel %.2e | bias b: abs %.2e N(m) rel %.2e | gravity: abs %.2e rel %.2e\n", M.abs, M.rel,
              bias.abs, bias.rel, grav.abs, grav.rel);
  std::printf("  [momentum] linear abs %.2e kg m/s rel %.2e | angular abs %.2e kg m^2/s rel %.2e\n", hlin.abs, hlin.rel, hang.abs,
              hang.rel);
  // Tolerances (BENCHMARKS.md "M2 model agreement"): about 5-10x the measured floor, which is set by
  // the MJCF's printed precision (body quaternions to 6 significant digits, positions to 1e-6 m) and,
  // for the inertia-dependent quantities, by the 1 g pelvis/torso mass assignment checked above.
  EXPECT_LE(mtot_err, 2e-6);        // measured 7.2e-7 kg (printed masses)
  EXPECT_LE(com_b.abs, 5e-5);       // world CoM per body; 2.9e-5 m, torso (moved 1 g)
  EXPECT_LE(inertia_b.rel, 1e-3);   // world inertia per body; 5.2e-4, pelvis (1 g contour link)
  EXPECT_LE(pos.abs, 2e-6);         // 4.5e-7 m
  EXPECT_LE(rot.abs, 1e-5);         // 2.1e-6 (Frobenius of R_mj^T R_pin - I)
  EXPECT_LE(axis.abs, 1e-5);        // 1.5e-6
  EXPECT_LE(com.abs, 2e-6);         // 2.6e-7 m
  EXPECT_LE(M.rel, 2e-6);           // 2.5e-7 of max |M_ij|
  EXPECT_LE(bias.rel, 5e-6);        // 6.7e-7 of max |b_i|
  EXPECT_LE(grav.rel, 2e-6);        // 3.0e-7
  EXPECT_LE(hlin.rel, 5e-5);        // 1.2e-5 (3e-5 kg m/s)
  EXPECT_LE(hang.rel, 2e-5);        // 3.4e-6
}

// ---- torque signs and forward dynamics (no contact, no joint-limit constraints) ----------------------------
// MuJoCo motor actuator a (gear 1) applies +ctrl on its joint's DoF; Pinocchio's tau_j acts along the
// same joint axis. Forward dynamics then agree through qacc = T vdot + Tdot v.
TEST(ModelAgreement, ActuatorTorquesAndForwardDynamicsAgree) {
  Fixture f;
  const pinocchio::Model& pm = f.robot.model();
  f.m->opt.disableflags |= mjDSBL_CONTACT | mjDSBL_LIMIT;  // isolate rigid-body dynamics
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  const auto& L = f.robot.limits();
  Worst act, acc;
  VectorXd q, v, tau = VectorXd::Zero(29);
  for (int s = 0; s < kSamples; ++s) {
    f.randomState(q, v);
    f.map.toMujoco(q, v, f.d->qpos, f.d->qvel);
    for (int j = 0; j < 23; ++j) {
      tau(6 + j) = 0.9 * L.effort(j) * u(f.rng);
      f.d->ctrl[f.map.mjActuator(j)] = tau(6 + j);
    }
    mj_forward(f.m.get(), f.d.get());
    double a = 0.0;
    for (int i = 0; i < 6; ++i) a = std::max(a, std::abs(f.d->qfrc_actuator[i]));  // no force on the base
    for (int j = 0; j < 23; ++j) a = std::max(a, std::abs(f.d->qfrc_actuator[f.map.mjDof(j)] - tau(6 + j)));
    act.add(a, tau.lpNorm<Eigen::Infinity>(), 1.0);
    const MatrixXd T = f.map.velocityMap(q);
    VectorXd tdv = VectorXd::Zero(29);
    tdv.head<3>() = T.topLeftCorner<3, 3>() * v.segment<3>(3).cross(v.head<3>());
    const VectorXd qacc = Eigen::Map<const VectorXd>(f.d->qacc, 29);
    const VectorXd vdot_mj = T.transpose() * (qacc - tdv);  // T is orthogonal (rotation + permutation)
    const VectorXd vdot_pin = pinocchio::aba(pm, f.pd, q, v, tau);
    acc.add((vdot_mj - vdot_pin).lpNorm<Eigen::Infinity>(), vdot_pin.lpNorm<Eigen::Infinity>(), 1.0);
  }
  std::printf("  [torques] actuator -> generalized force: max error %.2e N m (rel %.2e)\n", act.abs, act.rel);
  std::printf("  [forward dynamics] vdot: abs %.2e (m/s^2, rad/s^2) rel %.2e\n", acc.abs, acc.rel);
  EXPECT_LE(act.abs, 1e-12);
  EXPECT_LE(acc.rel, 1e-5);
}

// ---- joint armature (D-025): the plant receives the controllers' value by name ------------------------------
TEST(ModelAgreement, ArmatureCopiedByNameKeepsMassMatrixAndDynamicsInAgreement) {
  const model::RobotModel robot(kUrdf, model::kAssumedG1Armature);
  sim::MjModelPtr m = sim::loadModel(kMjcf, HC_G1_MESH_DIR);
  sim::MjDataPtr d(mj_makeData(m.get()));
  const sim::StateMap map(*m, robot.model());
  map.copyArmature(robot.model(), *m);
  m->opt.disableflags |= mjDSBL_CONTACT | mjDSBL_LIMIT;
  pinocchio::Data pd(robot.model());
  std::mt19937_64 rng(5);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  Worst M, acc;
  for (int s = 0; s < 200; ++s) {
    VectorXd q = pinocchio::randomConfiguration(robot.model(), -VectorXd::Ones(30), VectorXd::Ones(30));
    for (int j = 0; j < 23; ++j) q(7 + j) = robot.limits().q_min(j) + 0.5 * (u(rng) + 1.0) * (robot.limits().q_max(j) - robot.limits().q_min(j));
    VectorXd v(29), tau = VectorXd::Zero(29);
    for (int i = 0; i < 29; ++i) v(i) = u(rng);
    for (int j = 0; j < 23; ++j) {
      tau(6 + j) = 0.5 * robot.limits().effort(j) * u(rng);
      d->ctrl[map.mjActuator(j)] = tau(6 + j);
    }
    map.toMujoco(q, v, d->qpos, d->qvel);
    mj_forward(m.get(), d.get());
    std::vector<mjtNum> dense(29 * 29);
    mj_fullM(m.get(), d.get(), dense.data());
    const MatrixXd Mmj = Eigen::Map<Eigen::Matrix<double, 29, 29, Eigen::RowMajor>>(dense.data());
    pinocchio::crba(robot.model(), pd, q);
    MatrixXd Mp = pd.M;
    Mp.triangularView<Eigen::StrictlyLower>() = Mp.transpose().triangularView<Eigen::StrictlyLower>();
    const MatrixXd T = map.velocityMap(q);
    M.add((T.transpose() * Mmj * T - Mp).cwiseAbs().maxCoeff(), Mp.cwiseAbs().maxCoeff(), 1e-6);
    VectorXd tdv = VectorXd::Zero(29);
    tdv.head<3>() = T.topLeftCorner<3, 3>() * v.segment<3>(3).cross(v.head<3>());
    const VectorXd vdot_mj = T.transpose() * (Eigen::Map<const VectorXd>(d->qacc, 29) - tdv);
    const VectorXd vdot_pin = pinocchio::aba(robot.model(), pd, q, v, tau);
    acc.add((vdot_mj - vdot_pin).lpNorm<Eigen::Infinity>(), vdot_pin.lpNorm<Eigen::Infinity>(), 1.0);
  }
  std::printf("  [armature %.3g] M rel %.2e, forward dynamics rel %.2e\n", model::kAssumedG1Armature, M.rel, acc.rel);
  EXPECT_LE(M.rel, 2e-6);
  EXPECT_LE(acc.rel, 1e-5);
}

// ---- IMU frames (model side; hardware axes and signs are M11/M12) -----------------------------------------
TEST(ModelAgreement, ImuSitesMatchTheUrdfImuLinks) {
  Fixture f;
  const pinocchio::Model& pm = f.robot.model();
  VectorXd q, v;
  double perr = 0.0, rerr = 0.0;
  for (int s = 0; s < 100; ++s) {
    f.randomState(q, v);
    f.setMujoco(q, v);
    pinocchio::framesForwardKinematics(pm, f.pd, q);
    for (const char* name : {"imu_in_pelvis", "imu_in_torso"}) {
      const int site = mj_name2id(f.m.get(), mjOBJ_SITE, name);
      ASSERT_GE(site, 0) << name;
      ASSERT_TRUE(pm.existFrame(name)) << name;
      const pinocchio::SE3& X = f.pd.oMf[pm.getFrameId(name)];
      perr = std::max(perr, (X.translation() - Vector3d(f.d->site_xpos[3 * site], f.d->site_xpos[3 * site + 1], f.d->site_xpos[3 * site + 2])).norm());
      rerr = std::max(rerr, (mjMat(&f.d->site_xmat[9 * site]).transpose() * X.rotation() - Matrix3d::Identity()).norm());
    }
  }
  std::printf("  [imu] MJCF sites vs URDF links imu_in_pelvis / imu_in_torso: position %.2e m, rotation %.2e\n", perr, rerr);
  EXPECT_LE(perr, 2e-6);
  EXPECT_LE(rerr, 1e-5);
}

// ---- contact geometry and plant contact parameters -------------------------------------------------------
TEST(ModelAgreement, SoleFrameMatchesTheFootContactSpheres) {
  Fixture f;
  const pinocchio::Model& pm = f.robot.model();
  std::printf("  [plant] timestep %.4f s, integrator %d (0 Euler, 1 RK4, 2 implicit, 3 implicitfast), cone %d (0 pyramidal, 1 "
              "elliptic), gravity (%.3f, %.3f, %.3f)\n", f.m->opt.timestep, f.m->opt.integrator, f.m->opt.cone, f.m->opt.gravity[0],
              f.m->opt.gravity[1], f.m->opt.gravity[2]);
  EXPECT_NEAR(f.m->opt.gravity[2], pm.gravity.linear().z(), 1e-12);
  for (const char* side : {"left", "right"}) {
    const std::string body = std::string(side) + "_ankle_roll_link";
    const int b = mj_name2id(f.m.get(), mjOBJ_BODY, body.c_str());
    ASSERT_GE(b, 0);
    std::vector<Vector3d> c;
    double radius = 0.0;
    for (int g = 0; g < f.m->ngeom; ++g) {
      if (f.m->geom_bodyid[g] != b || f.m->geom_type[g] != mjGEOM_SPHERE) continue;
      c.emplace_back(f.m->geom_pos[3 * g], f.m->geom_pos[3 * g + 1], f.m->geom_pos[3 * g + 2]);
      radius = f.m->geom_size[3 * g];
      std::printf("  [contact] %s sphere at (%.3f, %.3f, %.3f) r %.3f, condim %d, friction (%.3g, %.3g, %.3g)\n", side, c.back().x(),
                  c.back().y(), c.back().z(), radius, f.m->geom_condim[g], f.m->geom_friction[3 * g], f.m->geom_friction[3 * g + 1],
                  f.m->geom_friction[3 * g + 2]);
    }
    ASSERT_EQ(c.size(), 4u);
    // The sphere centres are in the body frame; with no ipos/quat offset the MJCF body frame is the URDF
    // link frame (checked above). Sole frame (RobotModel): (0.035, 0, -0.035) in ankle_roll_link.
    const auto sole = f.robot.soleFrame(std::string(side) == "left" ? model::Side::Left : model::Side::Right);
    const pinocchio::SE3 Ps = pm.frames[pm.frames[sole].parentFrame].placement.inverse() * pm.frames[sole].placement;
    double xmin = 1e9, xmax = -1e9, zc = 0.0;
    for (const auto& p : c) {
      xmin = std::min(xmin, p.x());
      xmax = std::max(xmax, p.x());
      zc += p.z() / 4.0;
    }
    EXPECT_NEAR(Ps.translation().x(), 0.5 * (xmin + xmax), 1e-12);       // sole reference at the rectangle centre (x)
    EXPECT_NEAR(Ps.translation().z(), zc - radius, 1e-12);               // sole plane = sphere bottoms
    EXPECT_NEAR(Ps.translation().y(), 0.0, 1e-12);
    for (const auto& p : c) EXPECT_NEAR(p.z(), zc, 1e-12);               // all four on one plane
    std::printf("  [contact] %s support rectangle x in [%.3f, %.3f] (half length %.4f), heel/toe half widths from the spheres; "
                "MPC uses X = %.4f, Y = %.4f (0.85 margin, D-019)\n", side, xmin, xmax, 0.5 * (xmax - xmin), 0.085 * 0.85, 0.025 * 0.85);
  }
  const int floor = mj_name2id(f.m.get(), mjOBJ_GEOM, "floor");
  ASSERT_GE(floor, 0);
  std::printf("  [contact] floor friction (%.3g, %.3g, %.3g); MuJoCo uses the max over the pair -> plant sliding mu = %.3g "
              "(MPC assumes 0.6, D-019)\n", f.m->geom_friction[3 * floor], f.m->geom_friction[3 * floor + 1], f.m->geom_friction[3 * floor + 2],
              f.m->geom_friction[3 * floor]);
}
