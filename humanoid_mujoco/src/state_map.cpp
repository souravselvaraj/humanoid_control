#include "humanoid_mujoco/state_map.hpp"

#include <Eigen/Geometry>

#include <stdexcept>

namespace hc::sim {

namespace {
Eigen::Matrix3d baseRotationXyzw(const Eigen::VectorXd& q) {
  return Eigen::Quaterniond(q(6), q(3), q(4), q(5)).normalized().toRotationMatrix();  // Eigen ctor: (w, x, y, z)
}
}  // namespace

StateMap::StateMap(const mjModel& m, const pinocchio::Model& pm) {
  if (m.nq != 30 || m.nv != 29 || m.njnt != 24 || m.jnt_type[0] != mjJNT_FREE || m.jnt_qposadr[0] != 0 || m.jnt_dofadr[0] != 0)
    throw std::runtime_error("StateMap: MuJoCo model must have a free root joint first and 23 hinges (nq 30, nv 29)");
  if (pm.nq != 30 || pm.nv != 29 || pm.njoints != 2 + kNj)
    throw std::runtime_error("StateMap: Pinocchio model must be a free-flyer with 23 joints (nq 30, nv 29)");
  for (int j = 0; j < kNj; ++j) {
    const auto pj = static_cast<pinocchio::JointIndex>(j + 2);
    const std::string& name = pm.names[pj];
    if (pm.joints[pj].idx_q() != 7 + j || pm.joints[pj].idx_v() != 6 + j || pm.joints[pj].nq() != 1)
      throw std::runtime_error("StateMap: unexpected Pinocchio index layout at joint " + name);
    const int mj = mj_name2id(&m, mjOBJ_JOINT, name.c_str());
    if (mj < 0 || m.jnt_type[mj] != mjJNT_HINGE) throw std::runtime_error("StateMap: no MuJoCo hinge named " + name);
    int act = -1;
    for (int a = 0; a < m.nu; ++a)
      if (m.actuator_trntype[a] == mjTRN_JOINT && m.actuator_trnid[2 * a] == mj) {
        if (act >= 0) throw std::runtime_error("StateMap: several actuators drive " + name);
        act = a;
      }
    if (act < 0) throw std::runtime_error("StateMap: no actuator drives " + name);
    names_.push_back(name);
    mj_joint_.push_back(mj);
    mj_qpos_.push_back(m.jnt_qposadr[mj]);
    mj_dof_.push_back(m.jnt_dofadr[mj]);
    mj_actuator_.push_back(act);
  }
}

void StateMap::toMujoco(const Eigen::VectorXd& q, const Eigen::VectorXd& v, double* qpos, double* qvel) const {
  for (int i = 0; i < 3; ++i) qpos[i] = q(i);
  qpos[3] = q(6);  // w
  qpos[4] = q(3);
  qpos[5] = q(4);
  qpos[6] = q(5);
  const Eigen::Vector3d vw = baseRotationXyzw(q) * v.head<3>();
  for (int i = 0; i < 3; ++i) {
    qvel[i] = vw(i);
    qvel[3 + i] = v(3 + i);
  }
  for (int j = 0; j < kNj; ++j) {
    qpos[mjQpos(j)] = q(7 + j);
    qvel[mjDof(j)] = v(6 + j);
  }
}

void StateMap::toPinocchio(const double* qpos, const double* qvel, Eigen::VectorXd& q, Eigen::VectorXd& v) const {
  q.resize(30);
  v.resize(29);
  for (int i = 0; i < 3; ++i) q(i) = qpos[i];
  q(3) = qpos[4];
  q(4) = qpos[5];
  q(5) = qpos[6];
  q(6) = qpos[3];  // w
  const Eigen::Vector3d vw(qvel[0], qvel[1], qvel[2]);
  v.head<3>() = baseRotationXyzw(q).transpose() * vw;
  for (int i = 0; i < 3; ++i) v(3 + i) = qvel[3 + i];
  for (int j = 0; j < kNj; ++j) {
    q(7 + j) = qpos[mjQpos(j)];
    v(6 + j) = qvel[mjDof(j)];
  }
}

void StateMap::copyArmature(const pinocchio::Model& pm, mjModel& m) const {
  for (int i = 0; i < 6; ++i) m.dof_armature[i] = 0.0;
  for (int j = 0; j < kNj; ++j) m.dof_armature[mjDof(j)] = pm.armature(6 + j);
}

Eigen::MatrixXd StateMap::velocityMap(const Eigen::VectorXd& q) const {
  Eigen::MatrixXd T = Eigen::MatrixXd::Zero(29, 29);
  T.topLeftCorner<3, 3>() = baseRotationXyzw(q);
  T.block<3, 3>(3, 3).setIdentity();
  for (int j = 0; j < kNj; ++j) T(mjDof(j), 6 + j) = 1.0;
  return T;
}

}  // namespace hc::sim
