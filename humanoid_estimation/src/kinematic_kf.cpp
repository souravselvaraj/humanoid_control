#include "humanoid_estimation/kinematic_kf.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>

namespace hc::estimation {

namespace {
constexpr int kMaxMeas = 14;  // 2 feet x (3 position + 3 velocity + 1 height)
using MeasMatrix = Eigen::Matrix<double, Eigen::Dynamic, 12, 0, kMaxMeas, 12>;
using MeasVector = Eigen::Matrix<double, Eigen::Dynamic, 1, 0, kMaxMeas, 1>;
using MeasSquare = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, 0, kMaxMeas, kMaxMeas>;
using GainMatrix = Eigen::Matrix<double, 12, Eigen::Dynamic, 0, 12, kMaxMeas>;
}  // namespace

KinematicKf::KinematicKf(const model::RobotModel& robot, KfSettings settings) : robot_(robot), s_(settings), data_(robot.model()) {
  const auto& m = robot_.model();
  q_fk_ = pinocchio::neutral(m);  // base at the origin with identity orientation: placements in the base frame
  v_fk_.setZero(m.nv);
  J_.setZero(6, m.nv);
  if (!m.existFrame("imu_in_pelvis")) throw std::runtime_error("KinematicKf: frame imu_in_pelvis not in the model");
  pinocchio::framesForwardKinematics(m, data_, q_fk_);
  const pinocchio::SE3& X = data_.oMf[m.getFrameId("imu_in_pelvis")];
  R_bi_ = X.rotation();
  r_imu_ = X.translation();
  st_.q.setZero(m.nq);
  st_.v.setZero(m.nv);
  st_.source = common::RobotState::Source::Estimated;
}

void KinematicKf::kinematics(const common::RobotObservation& obs) {
  const auto& m = robot_.model();
  q_fk_.tail(model::RobotModel::kNj) = obs.joints.q;
  pinocchio::computeJointJacobians(m, data_, q_fk_);
  pinocchio::updateFramePlacements(m, data_);
  for (int i = 0; i < 2; ++i) {
    const auto f = robot_.soleFrame(static_cast<model::Side>(i));
    fk_[static_cast<std::size_t>(i)] = data_.oMf[f].translation();  // base frame (base at identity)
    J_.setZero();
    pinocchio::getFrameJacobian(m, data_, f, pinocchio::LOCAL_WORLD_ALIGNED, J_);
    vrel_[static_cast<std::size_t>(i)] = J_.topRightCorner(3, model::RobotModel::kNj) * obs.joints.dq;  // joints only
  }
}

void KinematicKf::reset(const Eigen::Vector3d& p_b, const Eigen::Vector3d& v_b, const common::RobotObservation& obs) {
  const Eigen::Quaterniond qi(obs.imu.quat_wxyz(0), obs.imu.quat_wxyz(1), obs.imu.quat_wxyz(2), obs.imu.quat_wxyz(3));
  R_ = qi.toRotationMatrix() * R_bi_.transpose();
  w_ = R_bi_ * obs.imu.gyro;
  kinematics(obs);
  x_.segment<3>(0) = p_b;
  x_.segment<3>(3) = v_b;
  for (int i = 0; i < 2; ++i) x_.segment<3>(6 + 3 * i) = p_b + R_ * fk_[static_cast<std::size_t>(i)];
  P_.setZero();
  P_.diagonal().segment<3>(0).setConstant(1e-6);
  P_.diagonal().segment<3>(3).setConstant(1e-4);
  P_.diagonal().segment<6>(6).setConstant(1e-6);
  contact_prev_ = {true, true};
  publish(obs);
}

void KinematicKf::update(const common::RobotObservation& obs, const std::array<bool, 2>& contact, double dt) {
  // ---- IMU: orientation, angular velocity, base acceleration ----------------------------------------------
  const Eigen::Quaterniond qi(obs.imu.quat_wxyz(0), obs.imu.quat_wxyz(1), obs.imu.quat_wxyz(2), obs.imu.quat_wxyz(3));
  R_ = qi.toRotationMatrix() * R_bi_.transpose();
  w_ = R_bi_ * obs.imu.gyro;
  const Eigen::Vector3d f_b = R_bi_ * obs.imu.accel;  // specific force at the IMU point, base axes
  const Eigen::Vector3d a = R_ * (f_b - w_.cross(w_.cross(r_imu_))) + Eigen::Vector3d(0.0, 0.0, -9.81);
  kinematics(obs);

  // ---- predict ---------------------------------------------------------------------------------------------
  x_.segment<3>(0) += dt * x_.segment<3>(3) + 0.5 * dt * dt * a;
  x_.segment<3>(3) += dt * a;
  Eigen::Matrix<double, 12, 12> A = Eigen::Matrix<double, 12, 12>::Identity();
  A.block<3, 3>(0, 3).diagonal().setConstant(dt);
  P_ = A * P_ * A.transpose();
  const double qa = s_.accel_noise * s_.accel_noise * dt;
  P_.block<3, 3>(0, 0).diagonal().array() += 0.25 * dt * dt * qa;
  P_.block<3, 3>(3, 3).diagonal().array() += qa;
  for (int i = 0; i < 2; ++i) {
    const double sf = contact[static_cast<std::size_t>(i)] ? s_.foot_noise_stance : s_.foot_noise_swing;
    P_.block<3, 3>(6 + 3 * i, 6 + 3 * i).diagonal().array() += sf * sf * dt;
    // Touchdown: start the foot at its kinematic position (its swing-phase estimate is meaningless).
    if (contact[static_cast<std::size_t>(i)] && !contact_prev_[static_cast<std::size_t>(i)]) {
      x_.segment<3>(6 + 3 * i) = x_.segment<3>(0) + R_ * fk_[static_cast<std::size_t>(i)];
      P_.block<3, 12>(6 + 3 * i, 0).setZero();
      P_.block<12, 3>(0, 6 + 3 * i).setZero();
      P_.block<3, 3>(6 + 3 * i, 6 + 3 * i) = (s_.kin_pos_noise * s_.kin_pos_noise) * Eigen::Matrix3d::Identity() + P_.block<3, 3>(0, 0);
    }
  }
  contact_prev_ = contact;

  // ---- update with the stance feet -------------------------------------------------------------------------
  MeasMatrix H(0, 12);
  MeasVector r(0), noise(0);
  int m = 0;
  H.resize(kMaxMeas, 12);
  r.resize(kMaxMeas);
  noise.resize(kMaxMeas);
  H.setZero();
  for (int i = 0; i < 2; ++i) {
    if (!contact[static_cast<std::size_t>(i)]) continue;
    const auto ii = static_cast<std::size_t>(i);
    // p_i - p_b = R fk_i
    H.block<3, 3>(m, 0) = -Eigen::Matrix3d::Identity();
    H.block<3, 3>(m, 6 + 3 * i) = Eigen::Matrix3d::Identity();
    r.segment<3>(m) = R_ * fk_[ii] - (x_.segment<3>(6 + 3 * i) - x_.segment<3>(0));
    noise.segment<3>(m).setConstant(s_.kin_pos_noise * s_.kin_pos_noise);
    m += 3;
    // v_b = -R (w x fk_i + J_i dq)  (stance foot at rest)
    H.block<3, 3>(m, 3) = Eigen::Matrix3d::Identity();
    r.segment<3>(m) = -R_ * (w_.cross(fk_[ii]) + vrel_[ii]) - x_.segment<3>(3);
    noise.segment<3>(m).setConstant(s_.kin_vel_noise * s_.kin_vel_noise);
    m += 3;
    // p_i,z = ground
    H(m, 6 + 3 * i + 2) = 1.0;
    r(m) = s_.ground_height - x_(6 + 3 * i + 2);
    noise(m) = s_.height_noise * s_.height_noise;
    m += 1;
  }
  if (m > 0) {
    const auto Hm = H.topRows(m);
    MeasSquare S = Hm * P_ * Hm.transpose();
    S.diagonal() += noise.head(m);
    // K = P H^T S^-1 via a Cholesky solve (no explicit inverse): K^T = S^-1 (H P).
    const Eigen::LLT<MeasSquare> llt(S);
    const GainMatrix K = llt.solve(Hm * P_).transpose();
    x_ += K * r.head(m);
    const Eigen::Matrix<double, 12, 12> IKH = Eigen::Matrix<double, 12, 12>::Identity() - K * Hm;
    // Joseph form (keeps P symmetric positive semi-definite).
    MeasSquare Rm = MeasSquare::Zero(m, m);
    Rm.diagonal() = noise.head(m);
    P_ = IKH * P_ * IKH.transpose() + K * Rm * K.transpose();
  }
  for (int i = 0; i < 2; ++i) foot_[static_cast<std::size_t>(i)] = x_.segment<3>(6 + 3 * i);
  publish(obs);
}

void KinematicKf::publish(const common::RobotObservation& obs) {
  st_.t_ns = obs.t_ns;
  st_.q.head<3>() = x_.segment<3>(0);
  const Eigen::Quaterniond qb(R_);
  st_.q.segment<4>(3) << qb.x(), qb.y(), qb.z(), qb.w();  // Pinocchio (x, y, z, w)
  st_.q.tail(model::RobotModel::kNj) = obs.joints.q;
  st_.v.head<3>() = R_.transpose() * x_.segment<3>(3);  // LOCAL linear
  st_.v.segment<3>(3) = w_;                              // LOCAL angular
  st_.v.tail(model::RobotModel::kNj) = obs.joints.dq;
  st_.valid = true;
}

}  // namespace hc::estimation
