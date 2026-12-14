// Whole-body controller on the G1 (Pinocchio only; no MuJoCo): equilibrium, ideal-plant tracking (the
// WBC's own accelerations integrated on the rigid-body model, isolating task maths from contact
// compliance), strict-hierarchy preservation vs weighted compromise, task activation and level changes,
// contact activation, backend agreement. Every tick is verified independently by the controller.
#include "humanoid_model/robot_model.hpp"
#include "humanoid_wbc/tasks.hpp"
#include "humanoid_wbc/whole_body_controller.hpp"

#include <gtest/gtest.h>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>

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
