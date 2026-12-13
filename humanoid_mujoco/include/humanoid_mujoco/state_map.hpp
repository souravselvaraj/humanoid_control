// Pinocchio <-> MuJoCo state conventions for a free-floating robot (docs/MATHEMATICS.md §10).
//
//   Pinocchio  q = [p; quat (x, y, z, w); q_j],        v = [v_B; w_B; dq_j]   (base LOCAL: v_B = R^T pdot)
//   MuJoCo  qpos = [p; quat (w, x, y, z); joints],  qvel = [v_W; w_B; joints] (free joint: world linear
//                                                                               velocity of the body origin,
//                                                                               body-frame angular velocity)
// Joints are matched BY NAME; the MuJoCo joint order is not assumed to equal Pinocchio's.
//
// With qvel = T(q) v, T = blkdiag(R, I_3, P) (R: base rotation, P: joint permutation):
//   generalized forces  tau_pin = T^T tau_mj   (equal power)
//   mass matrix         M_pin   = T^T M_mj T
//   bias forces         b_pin   = T^T (c_mj + M_mj Tdot v),  Tdot v = [R (w_B x v_B); 0; 0]
#pragma once

#include <mujoco/mujoco.h>
#include <pinocchio/multibody/model.hpp>

#include <Eigen/Core>

#include <string>
#include <vector>

namespace hc::sim {

class StateMap {
 public:
  static constexpr int kNj = 23;

  // Throws std::runtime_error unless both models have a free root and the same 23 hinge joints (by
  // name), each driven by exactly one joint-transmission actuator in MuJoCo.
  StateMap(const mjModel& m, const pinocchio::Model& pm);

  void toMujoco(const Eigen::VectorXd& q, const Eigen::VectorXd& v, double* qpos, double* qvel) const;
  void toPinocchio(const double* qpos, const double* qvel, Eigen::VectorXd& q, Eigen::VectorXd& v) const;
  // T(q) (29 x 29) with qvel = T v.
  Eigen::MatrixXd velocityMap(const Eigen::VectorXd& q) const;

  // Indices for Pinocchio actuated joint j (0..22; q index 7 + j, v index 6 + j).
  int mjJoint(int j) const { return mj_joint_[static_cast<std::size_t>(j)]; }
  int mjQpos(int j) const { return mj_qpos_[static_cast<std::size_t>(j)]; }
  int mjDof(int j) const { return mj_dof_[static_cast<std::size_t>(j)]; }
  int mjActuator(int j) const { return mj_actuator_[static_cast<std::size_t>(j)]; }
  const std::vector<std::string>& jointNames() const { return names_; }

  // Copies the joint armature of the Pinocchio model (authoritative) to the MuJoCo model by joint name,
  // so that the plant's and the controllers' mass matrices agree (free-joint DoFs: 0).
  void copyArmature(const pinocchio::Model& pm, mjModel& m) const;

 private:
  std::vector<int> mj_joint_, mj_qpos_, mj_dof_, mj_actuator_;
  std::vector<std::string> names_;
};

}  // namespace hc::sim
