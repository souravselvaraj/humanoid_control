// Predictive actuator feasibility of an MPC plan (D-064; MATHEMATICS §9 "Joint torques of a plan"). The centroidal MPC plans
// momenta, joint velocities and contact wrenches; torque limits are enforced by the WBC only, at the current tick. This
// evaluates the full rigid-body inverse dynamics along the plan: the torques it would take to execute it, per stage.
//
// Diagnostics: it neither changes nor rejects a plan. Allocation-free after construction; needs its own pinocchio::Data.
#pragma once

#include "humanoid_interface/centroidal_ocp.hpp"
#include "humanoid_model/robot_model.hpp"

#include <pinocchio/multibody/data.hpp>

#include <Eigen/Core>

#include <vector>

namespace hc::mpc {

struct PlanTorques {
  int stages = 0;                    // evaluated stages: 0 .. stages-1 (N - 1: a stage needs its successor's velocity)
  std::vector<double> ratio;         // per stage: max_j |tau_j| / effort_j
  std::vector<int> joint;            // per stage: that joint (model order)
  std::vector<double> base_residual; // per stage: |unactuated force rows| / (m g): 0 for a plan consistent with the full dynamics
  double max_ratio = 0.0;            // over the stages
  int max_stage = -1, max_joint = -1;
  double max_base_residual = 0.0;
};

// Where the base acceleration of a stage comes from (the plan has none):
//   FiniteDifference - the neighbouring stage velocities; the unactuated rows then show the plan's inconsistency;
//   Balanced         - the one for which the stage's wrenches balance the unactuated rows exactly, given the joint
//                      accelerations: a_b = -M_bb^-1 (M_bj a_j + b_b - (J^T w)_b).
enum class BaseAcceleration { FiniteDifference, Balanced };

class PlanDynamics {
 public:
  PlanDynamics(const model::RobotModel& robot, int horizon);
  BaseAcceleration base_acceleration = BaseAcceleration::FiniteDifference;
  bool joint_acceleration = true;  // false: the stages' joint accelerations are taken as zero (diagnostics)
  // States xs (N + 1) and inputs us (N) in the CentroidalOcp layout, stage length dt. Stage k: q at the stage midpoint,
  // velocity v_k from the momentum equation with the stage's joint velocities, acceleration from the neighbouring stage
  // velocities, the stage's contact wrenches at the soles. tau = [RNEA(q, v, a) - sum J_i^T w_i]_joints (armature included).
  const PlanTorques& evaluate(const std::vector<Eigen::VectorXd>& xs, const std::vector<Eigen::VectorXd>& us, double dt);
  // The torques of stage k of the last evaluate() [N m] (model joint order).
  const Eigen::VectorXd& torque(int k) const { return tau_[static_cast<std::size_t>(k)]; }
  // The generalized acceleration used for stage k (Pinocchio: base LOCAL [lin; ang], joints).
  const Eigen::VectorXd& acceleration(int k) const { return acc_[static_cast<std::size_t>(k)]; }

 private:
  const model::RobotModel& robot_;
  pinocchio::Data data_;
  std::vector<Eigen::VectorXd> v_, tau_, acc_;
  Eigen::VectorXd q_, qk_, a_, dv_, f_;
  Eigen::MatrixXd J_;
  Eigen::PartialPivLU<Eigen::Matrix<double, 6, 6>> lu_;
  PlanTorques out_;
};

}  // namespace hc::mpc
