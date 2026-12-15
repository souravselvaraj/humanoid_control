// Torque-level whole-body controller (MATHEMATICS §11), weighted or strict hierarchical over the same
// tasks. Decision vector z = [a (nv); lambda_i of ACTIVE contacts; tau (nj)]. Hard constraints at every
// level: floating-base dynamics with armature, stabilized contact acceleration, contact wrench cones
// (inactive contacts carry no wrench), torque limits, joint viability. Every solution is verified
// independently (physical units) before it is reported usable.
#pragma once

#include "humanoid_model/robot_model.hpp"
#include "humanoid_optimization/qp/dense_qp.hpp"
#include "humanoid_wbc/lexicographic_solver.hpp"
#include "humanoid_wbc/task.hpp"

#include <pinocchio/multibody/data.hpp>
#include <pinocchio/spatial/se3.hpp>

#include <Eigen/Core>

#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace hc::wbc {

// A contact on any frame of the model (feet, hands, knees, ...): 6D surface or 3D point.
struct ContactSpec {
  enum class Type { Surface6D, Point3D };
  std::string name;
  std::string frame;            // Pinocchio frame; for surfaces the rectangle centre with the sole's axes
  Type type = Type::Surface6D;
  double mu = 0.6;              // Coulomb coefficient (the inscribed pyramid uses mu / sqrt(2))
  double half_x = 0.085 * 0.85, half_y = 0.025 * 0.85;  // surface rectangle half-extents [m]
};

enum class WbcMode { Weighted, Hierarchical };

// Where the base POSE enters the WBC problem (D-058; MATHEMATICS §11 "Orientation sensitivity"). With the base
// acceleration and velocity LOCAL, M, the Coriolis terms and every Jacobian in body axes are independent of the base
// pose, and the cones are expressed in the contact's own axes; the pose therefore enters only through these terms.
enum PoseTerm : unsigned {
  kPoseGravity = 1u,      // direction of gravity in the dynamics
  kPoseContactPos = 2u,   // contact anchor position feedback (hard)
  kPoseContactOri = 4u,   // contact anchor orientation feedback (hard)
  kPoseCom = 8u,          // CoM task (position and velocity error, feed-forward direction)
  kPoseBase = 16u,        // pelvis orientation task
  kPoseMomentum = 32u,    // centroidal angular momentum task (world-axes references)
  kPoseWrench = 64u,      // contact wrench references (world axes)
  kPoseSwing = 128u,      // swing-foot position and orientation tasks
  kPoseAll = 255u
};

struct WbcSettings {
  WbcMode mode = WbcMode::Hierarchical;
  std::string backend = "hpipm";   // dense QP backend: hpipm | proxqp (M4 benchmark)
  double contact_kp = 0.0;         // contact stabilization (hard constraint): position gain [1/s^2]
  double contact_kd = 10.0;        // velocity gain [1/s]
  double period = 0.002;           // control period [s] (joint velocity viability)
  double viability_horizon = 0.05; // look-ahead for the position viability bound [s]
  double max_joint_acceleration = 1000.0;  // |a_j| cap [rad/s^2] (bounded viability rows)
  // Level-QP regularization epsilon on the directions a level leaves free, in the SCALED variables (task
  // Hessians are O(1) there). Measured on the G1 (BENCHMARKS "M4"): eps <= 1e-8 makes HPIPM stall on
  // single-support problems with active friction rows (flat directions next to active inequalities);
  // 1e-7 is reliable. When active inequalities couple a level's task to its free directions, the one-shot
  // level optimum is biased: task residual off by up to sqrt(eps) |Z^T y*| (MATHEMATICS §11 "Regularization
  // bias", D-039); measured on the G1 hierarchical demos <= 6.5e-3 m/s^2 CoM acceleration. Weighted mode has
  // no free directions with the G1 task set (no bias). lex.refine_max_iter > 0 removes the bias
  // (proximal-point refinement). Preservation of every level's ACHIEVED rows is exact regardless of eps.
  LexSettings lex = LexSettings{1e-9, 1e-7, 1e-8, 1e-7};
  // Continuity (D-054): centre every level's regularization of its free directions at the previous certified solution
  // (a, wrenches of contacts active in both ticks, tau; zero for a newly active contact) instead of at the minimum-norm
  // point of the hard equalities. Levels' achieved rows and the hard constraints are unchanged. Off: the D-039 behaviour.
  bool continuity = false;
  qp::DenseQpSettings qp;          // level-QP backend tolerance and iteration cap
  // Level-QP backends from a factory instead of `backend` (fault injection in tests).
  std::function<std::unique_ptr<qp::DenseQpBackend>()> backend_factory;
  // Verification tolerances (physical units, MATHEMATICS §11).
  double tol_dynamics = 1e-6;      // relative to max(1, |b|_inf) [N, N m]
  double tol_contact = 1e-6;       // [m/s^2, rad/s^2] relative to max(1, |rhs|_inf)
  double tol_cone = 1e-6;          // relative to m g
  double tol_torque = 1e-6;        // relative to the effort limit
  double tol_viability = 1e-6;     // joint acceleration bounds [rad/s^2], relative to max(1, |bound|)
};

struct WbcOutput {
  bool ok = false;               // usable: solved and independently verified
  bool degraded = false;         // a lower level failed numerically; higher levels and hard rows hold
  LexStatus status = LexStatus::Ok;
  const char* reason = "";       // why not ok (static string: no allocation)
  Eigen::VectorXd a, tau;
  std::vector<Eigen::Matrix<double, 6, 1>> wrench;  // per contact [f; tau] world axes (zero if inactive; point: tau = 0)
  // Independent verification at the returned z (physical units): every original hard row (dynamics, contact
  // acceleration, wrench cones, torque limits, joint viability) and finiteness. ok requires all of them.
  bool finite = true;            // a, tau and the wrenches are finite
  double dynamics_residual = 0.0, contact_residual = 0.0, cone_violation = 0.0, torque_violation = 0.0;
  double viability_violation = 0.0;  // max over joints of the acceleration-bound violation, relative to max(1, |bound|)
  // Joints outside their viable set this tick: the position bound contradicted the velocity/acceleration
  // bounds. Their acceleration is restricted to the braking side of the velocity interval (no acceleration
  // toward the violated limit; MATHEMATICS §11) and the count is reported to the safety supervisor.
  int viability_conflicts = 0;
  int viability_conflict_joint = -1;  // the first such joint (model order), -1 if none
  std::vector<double> level_residual;  // ||W^{1/2}(A z - b)|| per level
  LexInfo lex;
  // On a first-level failure classified as infeasible (lex.hard_set_infeasible): the hard-constraint group
  // most violated at the phase-1 solution ("cone" with the contact index, "torque" or "viability" with
  // the joint index); nullptr otherwise.
  const char* infeasible_group = nullptr;
  int infeasible_index = -1;
  double setup_us = 0.0, solve_us = 0.0, total_us = 0.0;
};

class WholeBodyController {
 public:
  WholeBodyController(const model::RobotModel& robot, WbcSettings settings);

  int addContact(const ContactSpec& spec);                  // returns its index (inactive)
  // Activate: the anchor (stabilization target) is the frame pose measured at the next solve.
  void setContactActive(int contact, bool active);
  // Activate with an explicit anchor: the foothold on the terrain (e.g. from a planner). Preferred at
  // touchdown: a lightly loaded foot measured a fraction of a millimetre above the surface would otherwise
  // be held there by the position stabilization (D-030).
  void setContactActive(int contact, bool active, const pinocchio::SE3& anchor);
  const pinocchio::SE3& contactAnchor(int contact) const { return contacts_[static_cast<std::size_t>(contact)].anchor; }
  bool contactActive(int contact) const { return contacts_[static_cast<std::size_t>(contact)].active; }
  const ContactSpec& contact(int i) const { return contacts_[static_cast<std::size_t>(i)].spec; }
  int numContacts() const { return static_cast<int>(contacts_.size()); }

  Task& addTask(std::unique_ptr<Task> task);
  Task& task(const std::string& name);
  const std::vector<std::unique_ptr<Task>>& tasks() const { return tasks_; }
  template <class T> T& taskAs(const std::string& name) { return dynamic_cast<T&>(task(name)); }

  // One control tick at state (q, v) (Pinocchio coordinates) and controller time t.
  const WbcOutput& solve(const Eigen::VectorXd& q, const Eigen::VectorXd& v, double t);
  // A tick the caller refuses to solve (e.g. an invalid state, never given to Pinocchio): not ok, with reason.
  const WbcOutput& refuse(const char* reason);
  // Real-time preparation (D-045): solve once at (q, v) for EVERY contact pattern (all 2^n subsets of the
  // contacts) and size the failure classification, so that no later tick allocates when contacts change. The
  // contact set, anchors and task activations are restored afterwards. Not real time itself.
  void prewarm(const Eigen::VectorXd& q, const Eigen::VectorXd& v);
  // Fault injection (tests): the next n level-QP solves (of the current contact pattern) report failure.
  void injectSolverFailures(int n);

  // Diagnostics (D-058; simulation studies only, not the control path; nullptr/0 = off, the arithmetic is then unchanged):
  // the terms in diag_terms are evaluated at the configuration *diag_q (same joints, another base pose; LOCAL velocity
  // shared) instead of at q. Rows stay consistent: world-axes quantities are rotated between the two base frames.
  const Eigen::VectorXd* diag_q = nullptr;
  unsigned diag_terms = 0;
  // The scaled problem of the last solve (diagnostics and tests; valid until the next solve): min sum_k |B_k z - r_k|^2
  // s.t. Es z = e, l <= Cs z <= u, physical z = D zs.
  struct ProblemView {
    const Eigen::MatrixXd *Es, *Cs;
    const Eigen::VectorXd *e, *l, *u, *D, *zs;
    const std::vector<WeightedRows>* levels;
  };
  ProblemView lastProblem() const {
    return {&last_->Es, &last_->Cs, &last_->e, &last_->l, &last_->u, &last_->D, &last_->zs, &last_->levels};
  }

  const WbcState& state() const { return state_; }
  WbcSettings& settings() { return s_; }
  const model::RobotModel& robot() const { return robot_; }

 private:
  struct Contact {
    ContactSpec spec;
    pinocchio::FrameIndex frame = 0;
    bool active = false, capture_anchor = false;
    pinocchio::SE3 anchor;
    Eigen::MatrixXd cone;  // rows x dim, in the contact frame's axes
  };
  // Everything whose size depends on the active contacts: one per contact pattern (bitmask of active contacts),
  // created on first use or by prewarm() (D-045). Inactive tasks keep their (zero) rows, so the level sizes depend
  // on the pattern alone.
  struct PatternWork {
    Eigen::MatrixXd E, C, Es, Cs;
    Eigen::VectorXd e, l, u, D, z, zs, lres, centre;
    std::vector<WeightedRows> levels;
    std::unique_ptr<LexicographicSolver> solver;
    int viability_row = 0;
  };
  PatternWork& patternWork(unsigned mask);
  void computeTerms(pinocchio::Data& data, const Eigen::VectorXd& q, const Eigen::VectorXd& v);
  unsigned poseTerm(const std::string& task) const;
  void verify(WbcOutput& out, const PatternWork& W);

  const model::RobotModel& robot_;
  WbcSettings s_;
  pinocchio::Data data_;
  std::vector<Contact> contacts_;
  std::vector<std::unique_ptr<Task>> tasks_;
  LexicographicSolver::BackendFactory factory_;  // level-QP backends (fixed at construction)
  LexSettings lex_;
  std::vector<std::unique_ptr<PatternWork>> work_;  // indexed by the active-contact bitmask
  PatternWork* last_ = nullptr;                     // the pattern of the last solve
  WbcState state_;
  WbcOutput out_;
  std::unique_ptr<pinocchio::Data> diag_data_;  // D-058: model terms at *diag_q (created on first use)
  WbcState diag_state_;
  const Eigen::VectorXd* nle_ = nullptr;        // the bias force of this tick's dynamics rows
  // Pattern-independent workspaces.
  Eigen::MatrixXd M_, Jc_;
  Eigen::VectorXd drift_;
  std::vector<Eigen::Matrix<double, 6, Eigen::Dynamic>> J_;      // per contact frame Jacobian (LWA)
  std::vector<Eigen::Matrix<double, 6, 1>> rhs_;                  // per contact acceleration target
  // Per-tick level grouping and verification buffers (capacity kept: no allocation after warm-up).
  std::vector<int> level_ids_;
  std::vector<std::vector<Task*>> level_tasks_;
  Eigen::VectorXd dyn_, cres_, cone_buf_, zero_nv_;
  // Previous certified solution in a pattern-independent layout (D-054 continuity).
  Eigen::VectorXd prev_a_, prev_tau_;
  std::vector<Eigen::Matrix<double, 6, 1>> prev_w_;
  bool have_prev_ = false;
};

}  // namespace hc::wbc
