// Minimal G1 kinematic-centroidal MPC problem (docs/MATHEMATICS.md §9; modelling choices D-019).
//   state  x = (hbar = h_G / m in R^6 [lin; ang], q in Q)   storage 36, tangent 35
//   input  u = (w_L, w_R in R^6 [f; tau] world axes about the sole reference points, v_j in R^23)
// Dynamics: explicit Euler on hbar; v_b from A_b v_b = m hbar - A_j v_j (LU); q+ = q (+) dt v.
// Rows per stage k < N (fixed layout; contact mode by masks):
//   general [cone_L 16 | cone_R 16 | stance_L 6 | stance_R 6 | swing_L 1 | swing_R 1]
//   input boxes [w_L 6 | w_R 6 (swing: = 0) | v_j 23 (URDF velocity limits)]
//   state boxes (k >= 1) [q_j 23 (URDF position limits; HARD here, D-019 deviation 1)]
// Cost (Gauss-Newton): state and input references; on swing stages k < N also the swing-sole pose
// (position to the anchor raised by z_ref, orientation to the anchor's).
// Every stage owns its pinocchio::Data and scratch, so evaluate() of different stages may run in
// parallel. Derivatives are analytic (Pinocchio) and checked by finite differences in the tests.
#pragma once

#include "humanoid_contact/wrench_cone.hpp"
#include "humanoid_interface/centroidal_step.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_optimization/ocp/nonlinear_ocp.hpp"

#include <pinocchio/multibody/data.hpp>
#include <pinocchio/spatial/se3.hpp>

#include <array>
#include <memory>
#include <vector>

namespace hc::mpc {

struct CentroidalSettings {
  int N = 25;
  double dt = 0.02;
  double mu = 0.6;                        // D-019 assumption; pyramid uses mu / sqrt(2)
  double sole_half_x = 0.085 * 0.85;      // PLAN.md §6.3 simulation geometry with margin
  double sole_half_y = 0.025 * 0.85;
  double kc = 10.0;                       // stance stabilization gain [1/s]
  double kz = 10.0;                       // swing height stabilization gain [1/s]
  // Cost tolerances sigma (weight 1/sigma^2), physical units.
  double sigma_hlin = 0.05, sigma_hang = 0.05, sigma_pos = 0.01, sigma_ori = 0.05, sigma_joint = 0.2;
  Eigen::VectorXd sigma_joint_each;       // optional per-joint posture tolerance (size 23, model order); empty: sigma_joint
  double sigma_force = 50.0, sigma_torque = 5.0, sigma_jvel = 1.0;
  // Swing-foot pose tracking (stages k < N with the foot in swing): position [m], orientation [rad].
  double sigma_swing_pos = 0.005, sigma_swing_ori = 0.02;
  double terminal_factor = 10.0;
  // Track the centre of mass itself (D-060): the position term is |c(q) - c_ref|^2 / sigma_pos^2 (setComReference) instead
  // of |p_base - p_ref|^2 with a base reference offset by the nominal posture's CoM. Over planted feet the CoM moves only
  // about 0.78 times as far as the pelvis, so the base form asks for a CoM motion that is 22 % too small.
  bool track_com = false;
  // One-stage integrator of the dynamics rows (D-066; MATHEMATICS §10a). Cost, bounds, cones and the velocity-level stance
  // and swing rows (at the stage's start) are the same for all of them.
  Integrator integrator = Integrator::Euler;
};

class CentroidalOcp final : public ocp::NonlinearOcp {
 public:
  static constexpr int kNx = 35, kNxq = 36, kNu = 35, kNj = 23, kNg = 46;
  static constexpr int kRowCone = 0, kRowStance = 32, kRowSwing = 44;

  CentroidalOcp(const model::RobotModel& robot, CentroidalSettings settings);
  ~CentroidalOcp() override;
  CentroidalOcp(const CentroidalOcp&) = delete;
  CentroidalOcp& operator=(const CentroidalOcp&) = delete;

  int horizon() const override { return s_.N; }
  const ocp::NlpStageStructure& structure(int k) const override { return structure_[static_cast<std::size_t>(k)]; }
  void integrate(int k, const Eigen::VectorXd& x, const Eigen::VectorXd& dx, Eigen::VectorXd& out) const override;
  void difference(int k, const Eigen::VectorXd& x0, const Eigen::VectorXd& x1, Eigen::VectorXd& dx) const override;
  void differenceJacobian(int k, const Eigen::VectorXd& x0, const Eigen::VectorXd& x1, Eigen::MatrixXd& J) const override;
  void evaluate(int k, const Eigen::VectorXd& x, const Eigen::VectorXd& u, bool derivatives,
                ocp::StageEvaluation& e) const override;
  // Every stage owns its pinocchio::Data and scratch (work_[k]); differenceJacobian(k) uses work_[k] (D-053).
  bool parallelStages() const override { return true; }

  // ---- problem data (time-varying through masks; set between solves) ----
  void setStance(int k, bool left, bool right);
  bool stance(int k, model::Side side) const;
  // Foot targets per stage (walking: a new foothold after each touchdown inside the horizon).
  //   stance stage: the FOOTHOLD (stance rows, cone axes);
  //   swing stage:  the SWING TARGET pose and its velocity (vertical swing row, swing tracking cost).
  void setAnchor(model::Side side, const pinocchio::SE3& pose);            // foothold of every stage
  void setFoothold(int k, model::Side side, const pinocchio::SE3& pose);   // foothold of stage k
  void setSwingTarget(int k, model::Side side, const pinocchio::SE3& pose, const Eigen::Vector3d& velocity);
  // Convenience (standing/stepping in place): swing target = stage-k foothold raised by z_ref, velocity
  // zdot_ref e_z. Resolved when used (footTarget), so it follows later setFoothold/setAnchor calls; a later
  // setSwingTarget on the same stage and side replaces it.
  void setSwingReference(int k, model::Side side, double z_ref, double zdot_ref);
  const pinocchio::SE3& anchor(model::Side side) const;        // stage-0 foothold
  const pinocchio::SE3& foothold(int k, model::Side side) const;
  pinocchio::SE3 footTarget(int k, model::Side side) const;    // foothold if stance at k, else swing target
  Eigen::Vector3d swingVelocity(int k, model::Side side) const;
  void setStateReference(const Eigen::VectorXd& x_ref);           // all stages
  void setStateReference(int k, const Eigen::VectorXd& x_ref);    // one stage
  void setComReference(int k, const Eigen::Vector3d& c_ref);      // one stage, world [m]; used with track_com
  void setInputReference(const Eigen::VectorXd& u_ref);           // all stages
  void setInputReference(int k, const Eigen::VectorXd& u_ref);    // one stage (mode-consistent references)
  const Eigen::VectorXd& inputReference(int k) const { return u_ref_[static_cast<std::size_t>(k)]; }

  // Gravity-compensating input at state x for the given stance feet (v_j = 0, swing wrench 0):
  //   double support: vertical force split by the lever rule along y, the remaining moment about the
  //   CoM shared equally as sole torques; single support: m g on the stance foot, moment balanced by
  //   its own torque.
  Eigen::VectorXd referenceInput(const Eigen::VectorXd& x, bool left, bool right) const;
  // Input reference consistent with a CoM acceleration and a ZMP reference (LIP, D-033): total force
  // F = m (com_acc - g) acting through the ZMP; single support: F on the stance foot with the sole torque
  // that puts its CoP at the ZMP; double support: F split by the ZMP's position along the feet (lever
  // rule, clamped), any residual moment about the ZMP shared as sole torques.
  Eigen::VectorXd referenceInput(const Eigen::VectorXd& x, bool left, bool right, const Eigen::Vector3d& com_acc,
                                 const Eigen::Vector3d& zmp) const;
  // The same two references, computed in the caller's Pinocchio workspace into u (resized to kNu; no allocation once
  // sized; D-053). Bitwise equal to the allocating versions (the sole placements are the same products oMi * placement).
  void referenceInput(pinocchio::Data& data, const Eigen::VectorXd& x, bool left, bool right, const Eigen::Vector3d& com_acc,
                      const Eigen::Vector3d& zmp, Eigen::VectorXd& u) const;
  void referenceInput(pinocchio::Data& data, const Eigen::VectorXd& x, bool left, bool right, Eigen::VectorXd& u) const;
  // The LIP input reference with the wrenches stated at the given sole points (world): the planned footholds, where the
  // feet are (D-060). The versions above take the sole points from the reference configuration x, whose feet are not at
  // the footholds when x holds the nominal leg posture under a swaying pelvis.
  void referenceInputAtSoles(const Eigen::Vector3d& left_sole, const Eigen::Vector3d& right_sole, bool left, bool right,
                             const Eigen::Vector3d& com_acc, const Eigen::Vector3d& zmp, Eigen::VectorXd& u) const;
  // Upper bound on a stance foot's normal force (world z) at stage k (hard input box; +inf: none). Used to
  // ramp the load off a foot before a planned lift-off.
  void setNormalForceLimit(int k, model::Side side, double fz_max);
  double normalForceLimit(int k, model::Side side) const {
    return fz_max_.at(static_cast<std::size_t>(k))[static_cast<std::size_t>(side)];
  }
  Eigen::VectorXd gravityCompensation(const Eigen::VectorXd& x) const { return referenceInput(x, true, true); }
  // State x = (0, q).
  static Eigen::VectorXd stateFromConfiguration(const Eigen::VectorXd& q);

  // Diagnostics in physical units (allocates; NOT for real-time use): sole poses, sole spatial
  // velocities in the sole frame [lin; ang] for input u (v_b recovered as in the dynamics), CoM.
  struct SoleState {
    pinocchio::SE3 pose[2];
    Eigen::Matrix<double, 6, 1> velocity[2];
    Eigen::Vector3d com;
  };
  SoleState soleState(const Eigen::VectorXd& x, const Eigen::VectorXd& u) const;
  SoleState soleState(pinocchio::Data& d, const Eigen::VectorXd& x, const Eigen::VectorXd& u) const;  // caller's workspace
  struct SoleStateWork {  // caller's buffers (no allocation once sized; D-053)
    Eigen::VectorXd q, v;
    Eigen::MatrixXd J;
  };
  SoleState soleState(pinocchio::Data& d, SoleStateWork& w, const Eigen::VectorXd& x, const Eigen::VectorXd& u) const;

  // Diagnostics (allocates; NOT for real-time use; D-047): stage k's cost by group and its active constraints at
  // (x, u) (u ignored at k = N). Groups of 1/2 |W (.)|^2, terminal factor included: hbar lin, hbar ang, base
  // position, base orientation, joints, contact forces, sole torques, joint velocities, swing-foot pose.
  struct StageDiagnostics {
    std::array<double, 9> cost{};
    int cone_active = 0;               // stance wrench-cone rows within 1e-5 m g of their bound
    int joint_position_active = 0;     // joint position bounds within 1e-4 rad (k >= 1)
    int joint_velocity_active = 0;     // joint velocity bounds within 1e-4 rad/s
    int normal_force_cap_active = 0;   // lift-off normal-force caps within 1e-3 N
  };
  StageDiagnostics stageDiagnostics(int k, const Eigen::VectorXd& x, const Eigen::VectorXd& u) const;

  const CentroidalSettings& settings() const { return s_; }
  const model::RobotModel& robot() const { return robot_; }
  const contact::WrenchConeMatrix& cone() const { return cone_; }

 private:
  struct Work;
  const model::RobotModel& robot_;
  CentroidalSettings s_;
  double mass_, mg_;
  contact::WrenchConeMatrix cone_;
  std::vector<ocp::NlpStageStructure> structure_;
  std::vector<std::unique_ptr<Work>> work_;  // one per stage (thread-safe across stages)
  std::vector<std::array<bool, 2>> stance_;
  // Per stage, per side. A swing target is either absolute (swing_) or relative to the stage's foothold
  // (raised by swing_dz_; setSwingReference), selected by swing_relative_.
  std::vector<std::array<pinocchio::SE3, 2>> foothold_, swing_;
  std::vector<std::array<Eigen::Vector3d, 2>> swing_vel_;
  std::vector<std::array<double, 2>> swing_dz_;
  std::vector<std::array<double, 2>> fz_max_;   // per stage, per side (+inf: no bound)
  std::vector<std::array<bool, 2>> swing_relative_;
  Eigen::VectorXd wx_, wu_;
  std::vector<Eigen::VectorXd> x_ref_, u_ref_;
  std::vector<Eigen::Vector3d> c_ref_;  // track_com
};

}  // namespace hc::mpc
