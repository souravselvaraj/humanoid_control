// Whole-body controller on the G1 (Pinocchio only; no MuJoCo): equilibrium, ideal-plant tracking (the
// WBC's own accelerations integrated on the rigid-body model, isolating task maths from contact
// compliance), strict-hierarchy preservation vs weighted compromise, task activation and level changes,
// contact activation, backend agreement. Every tick is verified independently by the controller.
#include "humanoid_model/robot_model.hpp"
#include "humanoid_wbc/sensitivity.hpp"
#include "humanoid_wbc/tasks.hpp"
#include "humanoid_wbc/whole_body_controller.hpp"

#include <gtest/gtest.h>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/spatial/explog.hpp>

#include <cmath>
#include <cstdio>
#include <limits>
#include <numeric>

using namespace hc;
using Eigen::VectorXd;

namespace {

const std::string kUrdf = std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf";

const model::RobotModel& robot() {
  static const model::RobotModel r(kUrdf, model::kAssumedG1Armature);
  return r;
}

// Standing controller: both soles as 6D contacts; CoM (level 1), base orientation (level 2), posture and
// regularization (level 4). Gains: CoM omega_n = 10 rad/s, critically damped.
std::unique_ptr<wbc::WholeBodyController> makeStanding(wbc::WbcMode mode, const std::string& backend = "hpipm",
                                                       wbc::WbcSettings s = {}) {
  s.mode = mode;
  s.backend = backend;
  auto w = std::make_unique<wbc::WholeBodyController>(robot(), s);
  const auto& m = robot().model();
  for (const char* side : {"left", "right"}) {
    wbc::ContactSpec c;
    c.name = std::string(side) + "_foot";
    c.frame = std::string(side) + "_sole";
    w->setContactActive(w->addContact(c), true);
  }
  auto com = std::make_unique<wbc::ComTask>("com", 100.0, 20.0);
  com->level = 1;
  w->addTask(std::move(com));
  auto ori = std::make_unique<wbc::FrameOrientationTask>("base_orientation", m, "pelvis", 200.0, 28.0);
  ori->level = 2;
  w->addTask(std::move(ori));
  std::vector<int> all(23);
  std::iota(all.begin(), all.end(), 0);
  auto post = std::make_unique<wbc::PostureTask>("posture", all, 50.0, 14.0);
  post->level = 4;
  post->weight.setConstant(1.0);
  w->addTask(std::move(post));
  auto tq = std::make_unique<wbc::TorqueTask>("torque", 23);
  tq->level = 4;
  tq->weight.setConstant(1e-4);
  w->addTask(std::move(tq));
  return w;
}

VectorXd standingQ() { return robot().standingConfiguration(); }

void setReferencesToCurrent(wbc::WholeBodyController& w, const VectorXd& q) {
  pinocchio::Data d(robot().model());
  pinocchio::framesForwardKinematics(robot().model(), d, q);
  w.taskAs<wbc::ComTask>("com").c_ref = pinocchio::centerOfMass(robot().model(), d, q);
  w.taskAs<wbc::FrameOrientationTask>("base_orientation").R_ref = d.oMf[robot().model().getFrameId("pelvis")].rotation();
  w.taskAs<wbc::PostureTask>("posture").q_ref = q.tail(23);
}

}  // namespace

TEST(Wbc, StandingStillIsAnEquilibriumThatSatisfiesEveryHardRow) {
  for (auto mode : {wbc::WbcMode::Hierarchical, wbc::WbcMode::Weighted}) {
    auto w = makeStanding(mode);
    const VectorXd q = standingQ(), v = VectorXd::Zero(29);
    setReferencesToCurrent(*w, q);
    const auto& out = w->solve(q, v, 0.0);
    ASSERT_TRUE(out.ok) << out.reason;
    const double mg = robot().mass() * 9.81;
    std::printf("  [equilibrium %s] |a| %.2e, normal forces %.2f + %.2f N (m g %.2f), dyn res %.1e, contact res %.1e, cone %.1e, "
                "setup %.0f us solve %.0f us\n", mode == wbc::WbcMode::Weighted ? "weighted" : "hierarchical",
                out.a.lpNorm<Eigen::Infinity>(), out.wrench[0](2), out.wrench[1](2), mg, out.dynamics_residual, out.contact_residual,
                out.cone_violation, out.setup_us, out.solve_us);
    // Not exactly 0: the level-4 torque minimization trades a little posture acceleration for torque;
    // 1e-3 rad/s^2 is physically negligible (0.5 mrad over 1 s).
    EXPECT_LE(out.a.lpNorm<Eigen::Infinity>(), 1e-3);
    EXPECT_NEAR(out.wrench[0](2) + out.wrench[1](2), mg, 1e-6 * mg);
    EXPECT_LE(out.dynamics_residual, 1e-9);
    EXPECT_LE(out.contact_residual, 1e-9);
    EXPECT_LE(out.torque_violation, 0.0);
  }
}

TEST(Wbc, IdealPlantSquatTracksTheComWithFeetFixedAndExactDynamics) {
  // Integrate the WBC's accelerations on the rigid-body model (semi-implicit Euler, 2 ms): the hard contact
  // rows keep the feet fixed, the CoM follows a 5 cm squat, every tick verifies. With velocity-level
  // stabilization only (contact_kp = 0) the feet drift by the discretization error; the position term
  // (contact_kp > 0) removes it.
  for (double contact_kp : {0.0, 100.0}) {
    auto w = makeStanding(wbc::WbcMode::Hierarchical);
    w->settings().contact_kp = contact_kp;
    w->settings().contact_kd = 20.0;
    VectorXd q = standingQ(), v = VectorXd::Zero(29);
    setReferencesToCurrent(*w, q);
    pinocchio::Data d(robot().model());
    pinocchio::framesForwardKinematics(robot().model(), d, q);
    const auto lf = robot().soleFrame(model::Side::Left);
    const Eigen::Vector3d foot0 = d.oMf[lf].translation();
    auto& com = w->taskAs<wbc::ComTask>("com");
    com.c_ref -= Eigen::Vector3d(0, 0, 0.05);
    const double dt = 0.002;
    double worst_dyn = 0.0, worst_contact = 0.0;
    for (int k = 0; k < 1000; ++k) {  // 2 s
      const auto& out = w->solve(q, v, k * dt);
      ASSERT_TRUE(out.ok) << "tick " << k << ": " << out.reason;
      worst_dyn = std::max(worst_dyn, out.dynamics_residual);
      worst_contact = std::max(worst_contact, out.contact_residual);
      v += dt * out.a;
      q = pinocchio::integrate(robot().model(), q, dt * v);
    }
    pinocchio::framesForwardKinematics(robot().model(), d, q);
    const Eigen::Vector3d c = pinocchio::centerOfMass(robot().model(), d, q);
    const double foot_drift = (d.oMf[lf].translation() - foot0).norm();
    std::printf("  [ideal squat, contact kp %.0f] CoM error %.2e m, foot drift %.2e m, worst dyn res %.1e, contact res %.1e\n", contact_kp,
                (c - com.c_ref).norm(), foot_drift, worst_dyn, worst_contact);
    EXPECT_LE((c - com.c_ref).norm(), 1e-3);  // omega_n 10 rad/s: settled after 2 s
    EXPECT_LE(foot_drift, contact_kp > 0 ? 1e-5 : 3e-4);
    EXPECT_LE(worst_dyn, 1e-8);
    EXPECT_LE(worst_contact, 1e-8);
  }
}

TEST(Wbc, StrictHierarchyPreservesTheComLevelWhileWeightedModeCompromises) {
  // A posture reference far from standing (deep squat) conflicts with holding the CoM. Hierarchical: the
  // level-1 CoM residual is the same with and without the posture task. Weighted: the posture pulls the CoM.
  const VectorXd q = standingQ(), v = VectorXd::Zero(29);
  VectorXd far = q.tail(23);
  far(robot().jointIndexQ("left_knee_joint") - 7) += 0.8;
  far(robot().jointIndexQ("right_knee_joint") - 7) += 0.8;
  double res_alone = 0, res_conflict = 0, wres_alone = 0, wres_conflict = 0;
  for (int pass = 0; pass < 2; ++pass) {
    for (auto mode : {wbc::WbcMode::Hierarchical, wbc::WbcMode::Weighted}) {
      auto w = makeStanding(mode);
      setReferencesToCurrent(*w, q);
      auto& com = w->taskAs<wbc::ComTask>("com");
      com.c_ref.x() += 0.02;  // something to do at level 1
      auto& post = w->taskAs<wbc::PostureTask>("posture");
      if (pass == 1) {
        post.q_ref = far;
        post.weight.setConstant(100.0);  // a strong lower-priority pull
      }
      const auto& out = w->solve(q, v, 0.0);
      ASSERT_TRUE(out.ok) << out.reason;
      const double r = (com.A * VectorXd::Zero(com.A.cols())).size() ? 0.0 : 0.0;
      (void)r;
      // Level-1 residual measured directly on the CoM task rows at the returned z (a only enters).
      const double rc = (com.A.leftCols(29) * out.a - com.b).norm();
      if (mode == wbc::WbcMode::Hierarchical) (pass == 0 ? res_alone : res_conflict) = rc;
      else (pass == 0 ? wres_alone : wres_conflict) = rc;
    }
  }
  std::printf("  [hierarchy] CoM residual: hierarchical %.3e -> %.3e with the conflicting posture; weighted %.3e -> %.3e\n", res_alone,
              res_conflict, wres_alone, wres_conflict);
  EXPECT_NEAR(res_conflict, res_alone, 1e-6 * std::max(1.0, res_alone));
  EXPECT_GT(wres_conflict, wres_alone + 1e-3);
}

TEST(Wbc, TasksCanBeDeactivatedAndMovedBetweenLevels) {
  const VectorXd q = standingQ(), v = VectorXd::Zero(29);
  auto w = makeStanding(wbc::WbcMode::Hierarchical);
  setReferencesToCurrent(*w, q);
  auto& ori = w->taskAs<wbc::FrameOrientationTask>("base_orientation");
  auto& com = w->taskAs<wbc::ComTask>("com");
  ori.R_ref = Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitY()).toRotationMatrix() * ori.R_ref;  // pitch the torso
  com.c_ref.x() += 0.03;
  // Deactivated: the orientation task has no effect (its residual equals its rhs magnitude).
  ori.active = false;
  auto o1 = w->solve(q, v, 0.0);
  ASSERT_TRUE(o1.ok);
  // Its level stays, with zero rows (D-045: level sizes do not change with task activation): residual exactly 0.
  ASSERT_EQ(o1.level_residual.size(), 3u);
  EXPECT_EQ(o1.level_residual[1], 0.0);
  ori.active = true;
  // Orientation above the CoM: now the orientation is met exactly and the CoM is the compromise level.
  ori.level = 0;
  auto o2 = w->solve(q, v, 0.0);
  ASSERT_TRUE(o2.ok) << o2.reason;
  const double ori_res_top = (ori.A.leftCols(29) * o2.a - ori.b).norm();
  ori.level = 2;
  auto o3 = w->solve(q, v, 0.0);
  ASSERT_TRUE(o3.ok);
  const double com_res = (com.A.leftCols(29) * o3.a - com.b).norm();
  std::printf("  [levels] orientation residual at level 0: %.2e; CoM residual at level 1: %.2e\n", ori_res_top, com_res);
  // Achievable tasks are met up to the level regularization's O(eps) bias, which appears when hard
  // inequalities couple a task to free directions (the CoP is at the heel here): <= 2e-3 m/s^2 or rad/s^2.
  EXPECT_LE(ori_res_top, 2e-3);
  EXPECT_LE(com_res, 2e-3);
}

TEST(Wbc, InactiveContactCarriesNoWrenchAndActivationCapturesTheAnchor) {
  VectorXd q = standingQ();
  const VectorXd v = VectorXd::Zero(29);
  auto w = makeStanding(wbc::WbcMode::Hierarchical);
  setReferencesToCurrent(*w, q);
  w->setContactActive(0, false);  // left foot lifted
  // Put the CoM over the right sole so single support is statically feasible.
  pinocchio::Data d(robot().model());
  pinocchio::framesForwardKinematics(robot().model(), d, q);
  auto& com = w->taskAs<wbc::ComTask>("com");
  com.c_ref.y() = d.oMf[robot().soleFrame(model::Side::Right)].translation().y();
  const auto& out = w->solve(q, v, 0.0);
  ASSERT_TRUE(out.ok) << out.reason;
  EXPECT_EQ(out.wrench[0].norm(), 0.0);
  EXPECT_GT(out.wrench[1](2), 0.5 * robot().mass() * 9.81);
  EXPECT_LE(out.dynamics_residual, 1e-9);
  // Re-activation at a displaced configuration: the anchor is the frame pose at that solve (no jump).
  q(0) += 0.01;
  w->setContactActive(0, true);
  const auto& out2 = w->solve(q, v, 0.0);
  ASSERT_TRUE(out2.ok) << out2.reason;
  EXPECT_LE(out2.contact_residual, 1e-9);
}

TEST(Wbc, HpipmAndProxqpBackendsAgreeOnTheStandingProblem) {
  const VectorXd q = standingQ();
  VectorXd v = VectorXd::Zero(29);
  v(0) = 0.05;
  v(9) = 0.3;
  VectorXd tau[2];
  int i = 0;
  for (const char* backend : {"hpipm", "proxqp"}) {
    auto w = makeStanding(wbc::WbcMode::Weighted, backend);
    setReferencesToCurrent(*w, q);
    w->taskAs<wbc::ComTask>("com").c_ref.y() += 0.02;
    const auto& out = w->solve(q, v, 0.0);
    ASSERT_TRUE(out.ok) << backend << ": " << out.reason;
    tau[i++] = out.tau;
  }
  std::printf("  [backends] |tau_hpipm - tau_proxqp|_inf %.2e N m\n", (tau[0] - tau[1]).lpNorm<Eigen::Infinity>());
  EXPECT_LE((tau[0] - tau[1]).lpNorm<Eigen::Infinity>(), 1e-4);
}

// ---- Certification of the WBC output (review finding 7) -----------------------------------------------------
namespace {
// A level-QP backend that reports success but returns a corrupted solution: NaN, or the true solution
// displaced far outside the hard inequalities. The WBC's independent verification must refuse both.
class LyingBackend final : public qp::DenseQpBackend {
 public:
  enum class Kind { NaN, Displaced };
  explicit LyingBackend(Kind k) : kind_(k) {}
  qp::DenseQpInfo solve(const Eigen::MatrixXd& H, const Eigen::VectorXd& g, const Eigen::MatrixXd& C, const Eigen::VectorXd& l,
                        const Eigen::VectorXd& u, Eigen::VectorXd& y) override {
    qp::DenseQpInfo i = inner_.solve(H, g, C, l, u, y);
    if (kind_ == Kind::NaN) y(0) = std::numeric_limits<double>::quiet_NaN();
    else y.array() += 10.0;
    i.ok = true;
    i.status = 0;
    return i;
  }
  const char* name() const override { return "lying"; }

 private:
  Kind kind_;
  qp::HpipmDenseBackend inner_;
};
}  // namespace

TEST(Wbc, ABackendReportingSuccessWithANonFiniteOrInfeasiblePointIsNotCertified) {
  const VectorXd q = standingQ(), v = VectorXd::Zero(29);
  for (auto kind : {LyingBackend::Kind::NaN, LyingBackend::Kind::Displaced}) {
    for (auto mode : {wbc::WbcMode::Weighted, wbc::WbcMode::Hierarchical}) {
      wbc::WbcSettings s;
      s.backend_factory = [kind] { return std::make_unique<LyingBackend>(kind); };
      auto w = makeStanding(mode, "hpipm", s);
      setReferencesToCurrent(*w, q);
      const auto& out = w->solve(q, v, 0.0);
      EXPECT_EQ(out.status, wbc::LexStatus::Ok);  // the solver believed its backend
      EXPECT_FALSE(out.ok);                       // the verification did not
      if (kind == LyingBackend::Kind::NaN) {
        EXPECT_FALSE(out.finite);
        EXPECT_STREQ(out.reason, "non-finite output");
      } else {
        EXPECT_TRUE(out.finite);
        // z = zbar + N y keeps the equalities exactly; the displaced y violates an inequality group.
        const std::string r = out.reason;
        EXPECT_TRUE(r == "cone violation" || r == "torque limit" || r == "joint viability") << r;
      }
      std::printf("  [certify] %s backend, %s: ok %d, reason \"%s\"\n", kind == LyingBackend::Kind::NaN ? "NaN" : "displaced",
                  mode == wbc::WbcMode::Weighted ? "weighted" : "hierarchical", out.ok, out.reason);
    }
  }
}

TEST(Wbc, AJointOutsideItsViableSetBrakesAndIsReported) {
  // Left knee 1 mrad below its upper limit, moving toward it at 2 rad/s, with a 50 rad/s^2 acceleration
  // capability: stopping before the limit needs 2 (q_max - q - v h) / h^2 = -81 rad/s^2 < -50: no acceleration
  // within the capability is viable. The joint must not accelerate toward the limit (a <= 0), must stay within
  // its capability (a >= -50), the tick must still be certified, and the conflict reported.
  wbc::WbcSettings s;
  s.max_joint_acceleration = 50.0;
  for (auto mode : {wbc::WbcMode::Weighted, wbc::WbcMode::Hierarchical}) {
    auto w = makeStanding(mode, "hpipm", s);
    VectorXd q = standingQ(), v = VectorXd::Zero(29);
    setReferencesToCurrent(*w, q);
    int knee = -1;
    for (int j = 0; j < 23; ++j)
      if (robot().jointNames()[static_cast<std::size_t>(j)] == "left_knee_joint") knee = j;
    ASSERT_GE(knee, 0);
    q(7 + knee) = robot().limits().q_max(knee) - 1e-3;
    v(6 + knee) = 2.0;
    // Ask the posture task to drive the knee further toward the limit (the conflict must win over it).
    w->taskAs<wbc::PostureTask>("posture").q_ref(knee) = robot().limits().q_max(knee) + 0.5;
    const auto& out = w->solve(q, v, 0.0);
    ASSERT_TRUE(out.ok) << out.reason;
    EXPECT_EQ(out.viability_conflicts, 1);
    EXPECT_EQ(out.viability_conflict_joint, knee);
    EXPECT_LE(out.a(6 + knee), 1e-9);
    EXPECT_GE(out.a(6 + knee), -50.0 - 1e-6);
    EXPECT_LE(out.viability_violation, 1e-6);
    std::printf("  [viability %s] knee acceleration %.2f rad/s^2 (braking side of [-50, 0])\n",
                mode == wbc::WbcMode::Weighted ? "weighted" : "hierarchical", out.a(6 + knee));
  }
}

// D-051: the joint-limit recovery task's rows. Beyond the limit: a PD back into the range (braking the outward velocity);
// inside but approaching faster than a_brake can stop before the limit: the deceleration that stops at the limit; otherwise,
// or on a disabled (stance-leg) joint, weight 0. Soft: the hard rows of the WBC decide what is feasible.
TEST(JointLimitRecoveryTask, RowsFollowTheStoppingDistanceAndThePositionError) {
  const int nj = 3;
  const Eigen::VectorXd qmin = Eigen::VectorXd::Constant(nj, -1.0), qmax = Eigen::VectorXd::Constant(nj, 1.0);
  wbc::JointLimitRecoveryTask task("joint_recovery", qmin, qmax, 400.0, 40.0, 50.0, 1000.0, 500.0);
  wbc::WbcState s;
  s.nv = 6 + nj;
  s.nj = nj;
  s.nz = s.nz_max = s.nv + nj;
  s.q = Eigen::VectorXd::Zero(7 + nj);
  s.q(6) = 1.0;
  s.v = Eigen::VectorXd::Zero(s.nv);
  s.q(7) = 1.02;    // joint 0: beyond the upper limit by 0.02, moving out at 0.5 rad/s
  s.v(6) = 0.5;
  s.q(8) = -0.95;   // joint 1: 0.05 inside the lower limit, moving out at 3 rad/s (stopping distance 0.09 > 0.05)
  s.v(7) = -3.0;
  s.q(9) = 0.5;     // joint 2: far inside
  s.v(8) = 1.0;
  task.update(s);
  EXPECT_EQ(task.active_rows, 2);
  EXPECT_NEAR(task.b(0), -400.0 * 0.02 - 40.0 * 0.5, 1e-9);
  EXPECT_NEAR(task.b(1), 9.0 / (2.0 * 0.05), 1e-6);  // toward the inside of the lower limit: +v^2 / (2 d)
  EXPECT_EQ(task.weight(2), 0.0);
  EXPECT_EQ(task.A(0, 6), 1.0);
  task.enabled(1) = 0.0;  // a stance-leg joint: left to balance
  task.update(s);
  EXPECT_EQ(task.active_rows, 1);
  EXPECT_EQ(task.weight(1), 0.0);
}

// ---- D-058: where the base pose enters the WBC -----------------------------------------------------------
namespace {
// The walking task set in single support (left stance, right swing) with every world-axes reference non-trivial.
std::unique_ptr<wbc::WholeBodyController> makeSingleSupport(const VectorXd& q) {
  auto w = makeStanding(wbc::WbcMode::Weighted);
  const auto& m = robot().model();
  w->settings().contact_kp = 100.0;
  w->settings().contact_kd = 20.0;
  auto am = std::make_unique<wbc::MomentumTask>("angular_momentum");
  am->weight.head<3>().setZero();
  am->gain.tail<3>().setConstant(10.0);
  am->h_ref.tail<3>() << 0.5, -0.8, 0.2;
  am->hdot_ref.tail<3>() << 3.0, -2.0, 1.0;
  w->addTask(std::move(am));
  auto wr = std::make_unique<wbc::WrenchTask>("left_wrench", 0, 6);
  wr->weight.setConstant(0.01);
  wr->lambda_ref << 12.0, -8.0, 310.0, 2.0, -3.0, 0.5;
  w->addTask(std::move(wr));
  auto sp = std::make_unique<wbc::FramePositionTask>("right_sole_position", m, "right_sole", 400.0, 40.0);
  auto so = std::make_unique<wbc::FrameOrientationTask>("right_sole_orientation", m, "right_sole", 400.0, 40.0);
  pinocchio::Data d(m);
  pinocchio::framesForwardKinematics(m, d, q);
  sp->weight.setConstant(2000.0);
  so->weight.setConstant(2000.0);
  sp->p_ref = d.oMf[m.getFrameId("right_sole")].translation() + Eigen::Vector3d(0.01, 0.0, 0.004);
  sp->v_ref << 0.1, 0.0, 0.05;
  sp->a_ref << 0.5, 0.1, -0.3;
  so->R_ref = d.oMf[m.getFrameId("right_sole")].rotation();
  w->addTask(std::move(sp));
  w->addTask(std::move(so));
  setReferencesToCurrent(*w, q);
  auto& com = w->taskAs<wbc::ComTask>("com");
  com.c_ref += Eigen::Vector3d(0.004, 0.006, -0.002);
  com.dc_ref << 0.05, 0.02, 0.0;
  com.ddc_ref << 0.4, -0.2, 0.1;
  w->task("com").weight.setConstant(1000.0);
  w->task("base_orientation").weight.setConstant(100.0);
  w->setContactActive(0, true, d.oMf[m.getFrameId("left_sole")]);
  w->setContactActive(1, false);
  return w;
}
// The same joints with the base rotated by the world rotation vector `th` about a pivot point and moved by dp.
VectorXd otherBasePose(const VectorXd& q, const Eigen::Vector3d& th, const Eigen::Vector3d& pivot, const Eigen::Vector3d& dp) {
  VectorXd o = q;
  const Eigen::Matrix3d E = pinocchio::exp3(th);
  o.head<3>() = pivot + E * (q.head<3>() - pivot) + dp;
  const Eigen::Quaterniond r(Eigen::Matrix3d(E * Eigen::Quaterniond(q(6), q(3), q(4), q(5)).toRotationMatrix()));
  o.segment<4>(3) << r.x(), r.y(), r.z(), r.w();
  return o;
}
VectorXd smallVelocity() {
  VectorXd v = VectorXd::Zero(29);
  for (int i = 0; i < 29; ++i) v(i) = 0.05 * std::sin(1.7 * i + 0.3);
  return v;
}
}  // namespace

// The base pose enters only through the listed terms: taking ALL of them from another pose q2 (rows rotated between the
// two world frames) reproduces the solution at q2 exactly, whatever the pose at which M, the Coriolis terms, the
// Jacobians and the cones are evaluated. Each term alone matters (leaving it out changes the torque).
TEST(WbcOrientation, TheBasePoseEntersOnlyThroughGravityReferencesAndAnchors) {
  const VectorXd q1 = standingQ(), v = smallVelocity();
  auto w = makeSingleSupport(q1);
  const VectorXd q2 = otherBasePose(q1, Eigen::Vector3d(0.03, -0.02, 0.05), q1.head<3>() - Eigen::Vector3d(0, 0, 0.7), Eigen::Vector3d(0.01, -0.02, 0.003));
  const wbc::WbcOutput direct = w->solve(q2, v, 0.0);
  ASSERT_TRUE(direct.ok) << direct.reason;
  w->diag_q = &q2;
  w->diag_terms = wbc::kPoseAll;
  const wbc::WbcOutput all = w->solve(q1, v, 0.0);
  ASSERT_TRUE(all.ok) << all.reason;
  auto rot = [](const VectorXd& q) { return Eigen::Quaterniond(q(6), q(3), q(4), q(5)).toRotationMatrix(); };
  const Eigen::Matrix3d Q = rot(q1) * rot(q2).transpose();
  EXPECT_LT((all.tau - direct.tau).lpNorm<Eigen::Infinity>(), 1e-5);
  EXPECT_LT((all.a - direct.a).lpNorm<Eigen::Infinity>(), 1e-4);
  EXPECT_LT((all.wrench[0].head<3>() - Q * direct.wrench[0].head<3>()).norm(), 1e-3);
  EXPECT_LT((all.wrench[0].tail<3>() - Q * direct.wrench[0].tail<3>()).norm(), 1e-4);
  for (unsigned term = 1u; term < 256u; term <<= 1) {
    w->diag_terms = wbc::kPoseAll & ~term;
    const wbc::WbcOutput& o = w->solve(q1, v, 0.0);
    ASSERT_TRUE(o.ok) << term << " " << o.reason;
    EXPECT_GT((o.tau - direct.tau).lpNorm<Eigen::Infinity>(), 1e-3) << "pose term " << term << " has no effect";
  }
  // Off: bit for bit the solve of a controller that never used the hook (same sequence of problems; HPIPM's dense backend
  // and the lexicographic workspaces are compared after identical histories, so any leakage of the hook would show).
  w->diag_q = nullptr;
  auto used = makeSingleSupport(q1), never = makeSingleSupport(q1);
  used->diag_q = &q2;
  used->diag_terms = wbc::kPoseAll;
  used->solve(q1, v, 0.0);
  used->diag_q = nullptr;
  const VectorXd a = used->solve(q1, v, 0.0).tau, b = used->solve(q1, v, 0.0).tau;
  const VectorXd c = never->solve(q1, v, 0.0).tau;
  std::printf("  [off] |used - never|_inf %.3e, repeated solve %.3e\n", (a - c).lpNorm<Eigen::Infinity>(), (a - b).lpNorm<Eigen::Infinity>());
  EXPECT_EQ((a - c).lpNorm<Eigen::Infinity>(), 0.0);
}

// d(tau)/d(tilt) from the fixed-active-set KKT system agrees with re-solving the WBC at +-eps.
TEST(WbcOrientation, FixedActiveSetSensitivityMatchesFiniteDifferences) {
  const VectorXd q = standingQ(), v = smallVelocity();
  auto w = makeSingleSupport(q);
  const Eigen::Vector3d pivot = q.head<3>() - Eigen::Vector3d(0, 0, 0.7);
  for (int axis = 0; axis < 2; ++axis) {
    ASSERT_TRUE(w->solve(q, v, 0.0).ok);
    const wbc::WbcProblemData p0 = wbc::WbcProblemData::capture(w->lastProblem());
    const double eps = 1e-5;
    wbc::WbcProblemData pp[2];
    VectorXd tau[2], qe[2];
    w->diag_terms = wbc::kPoseAll;
    for (int s = 0; s < 2; ++s) {
      qe[s] = otherBasePose(q, (s ? -eps : eps) * Eigen::Vector3d::Unit(axis), pivot, Eigen::Vector3d::Zero());
      w->diag_q = &qe[s];
      const auto& o = w->solve(q, v, 0.0);
      ASSERT_TRUE(o.ok);
      tau[s] = o.tau;
      pp[s] = wbc::WbcProblemData::capture(w->lastProblem());
      EXPECT_LT((pp[s].H - p0.H).lpNorm<Eigen::Infinity>(), 1e-6 * p0.H.lpNorm<Eigen::Infinity>());  // only g and e move
      EXPECT_EQ((pp[s].E - p0.E).lpNorm<Eigen::Infinity>(), 0.0);
      EXPECT_EQ((pp[s].C - p0.C).lpNorm<Eigen::Infinity>(), 0.0);
    }
    w->diag_q = nullptr;
    const auto act = wbc::activeRows(p0);
    const VectorXd dz = wbc::fixedActiveSetSensitivity(p0, (pp[0].g - pp[1].g) / (2 * eps), (pp[0].e - pp[1].e) / (2 * eps), act);
    const VectorXd dtau_kkt = p0.D.tail(23).cwiseProduct(dz.tail(23)), dtau_fd = (tau[0] - tau[1]) / (2 * eps);
    EXPECT_GT(dtau_fd.norm(), 10.0);  // [N m / rad]
    EXPECT_LT((dtau_kkt - dtau_fd).norm(), 2e-2 * dtau_fd.norm()) << "axis " << axis;
  }
}

// The solution is a function of the current state only: a solve at another state before it changes nothing. (D-058: the
// momentum map's time variation used the previous solve's CoM velocity, which Pinocchio reads but does not compute.)
TEST(Wbc, TheSolutionDoesNotDependOnThePreviousSolve) {
  const VectorXd q1 = standingQ(), v1 = smallVelocity(), v2 = -2.0 * v1;
  const VectorXd q2 = otherBasePose(q1, Eigen::Vector3d(0.03, -0.02, 0.05), q1.head<3>(), Eigen::Vector3d(0.01, -0.02, 0.003));
  auto fresh = makeSingleSupport(q1), used = makeSingleSupport(q1);
  used->solve(q2, v2, 0.0);
  const VectorXd a = fresh->solve(q1, v1, 0.0).tau, b = used->solve(q1, v1, 0.0).tau;
  EXPECT_EQ((a - b).lpNorm<Eigen::Infinity>(), 0.0);
  // dAg v is the drift of the centroidal momentum: h(q + dt v, v) - h(q - dt v, v) over 2 dt at zero acceleration.
  const auto& m = robot().model();
  const VectorXd drift = used->state().data->dAg * v1;
  pinocchio::Data d(m);
  const double dt = 1e-5;
  auto h = [&](double s) { return Eigen::VectorXd(pinocchio::computeCentroidalMomentum(m, d, pinocchio::integrate(m, q1, VectorXd(s * dt * v1)), v1).toVector()); };
  EXPECT_LT((drift - (h(1.0) - h(-1.0)) / (2 * dt)).norm(), 1e-5 * std::max(1.0, drift.norm()));
}
