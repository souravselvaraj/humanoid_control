#include "humanoid_estimation/kinematic_kf.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <stdexcept>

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
  if (!observationValid(obs) || !p_b.allFinite() || !v_b.allFinite())
    throw std::invalid_argument("KinematicKf::reset: invalid observation or initial state");
  const Eigen::Quaterniond qi(obs.imu.quat_wxyz(0), obs.imu.quat_wxyz(1), obs.imu.quat_wxyz(2), obs.imu.quat_wxyz(3));
  R_ = qi.normalized().toRotationMatrix() * R_bi_.transpose();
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
  status_ = KfStatus{};
  status_.initialized = true;
  gap_ = false;
  last_t_ns_ = obs.t_ns;
  publish(obs);
}

bool KinematicKf::observationValid(const common::RobotObservation& obs) const {
  const Eigen::Index nj = model::RobotModel::kNj;
  return obs.joints.q.size() == nj && obs.joints.dq.size() == nj && obs.joints.q.allFinite() && obs.joints.dq.allFinite() &&
         obs.imu.quat_wxyz.allFinite() && obs.imu.gyro.allFinite() && obs.imu.accel.allFinite() &&
         std::abs(obs.imu.quat_wxyz.norm() - 1.0) <= 1e-3;
}

void KinematicKf::reject(const char* why) {
  status_.rejected = why;
  ++status_.rejected_count;
  st_.valid = st_.valid && !gap_;  // the state (and its time stamp) stays; it ages
  status_.valid = st_.valid;
}

void KinematicKf::update(const common::RobotObservation& obs, const std::array<double, 2>& confidence) {
  // ---- input checks: an invalid observation never touches the filter -------------------------------------
  if (!status_.initialized) return reject("not initialized");
  if (!observationValid(obs)) return reject("invalid observation");
  if (obs.t_ns <= last_t_ns_) return reject("non-increasing time stamp");
  const double dt = 1e-9 * static_cast<double>(obs.t_ns - last_t_ns_);
  if (dt > s_.max_dt) {
    gap_ = true;  // the prediction over an unobserved interval is not trusted: invalid until reset()
    st_.valid = false;
    return reject("observation gap");
  }
  x_backup_ = x_;
  P_backup_ = P_;
  status_.rejected = "";
  std::array<bool, 2> contact{};
  std::array<double, 2> conf{};
  for (int i = 0; i < 2; ++i) {
    const double c = std::isfinite(confidence[static_cast<std::size_t>(i)]) ? std::clamp(confidence[static_cast<std::size_t>(i)], 0.0, 1.0) : 0.0;
    contact[static_cast<std::size_t>(i)] = c >= s_.min_confidence;
    conf[static_cast<std::size_t>(i)] = c;
  }

  // ---- IMU: orientation, angular velocity, base acceleration ----------------------------------------------
  const Eigen::Quaterniond qi(obs.imu.quat_wxyz(0), obs.imu.quat_wxyz(1), obs.imu.quat_wxyz(2), obs.imu.quat_wxyz(3));
  R_ = qi.normalized().toRotationMatrix() * R_bi_.transpose();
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

  // ---- measurement rows of the stance feet (7 per foot: position 3, base velocity 3, height 1) --------------
  MeasMatrix H(kMaxMeas, 12);
  MeasVector r(kMaxMeas), noise(kMaxMeas);
  H.setZero();
  std::array<int, 2> row0{{-1, -1}};
  int m = 0;
  for (int i = 0; i < 2; ++i) {
    status_.nis[static_cast<std::size_t>(i)] = 0.0;
    if (!contact[static_cast<std::size_t>(i)]) continue;
    const auto ii = static_cast<std::size_t>(i);
    const double scale = 1.0 / conf[ii];  // low confidence: larger measurement noise
    row0[ii] = m;
    // p_i - p_b = R fk_i
    H.block<3, 3>(m, 0) = -Eigen::Matrix3d::Identity();
    H.block<3, 3>(m, 6 + 3 * i) = Eigen::Matrix3d::Identity();
    r.segment<3>(m) = R_ * fk_[ii] - (x_.segment<3>(6 + 3 * i) - x_.segment<3>(0));
    noise.segment<3>(m).setConstant(scale * s_.kin_pos_noise * s_.kin_pos_noise);
    m += 3;
    // v_b = -R (w x fk_i + J_i dq)  (stance foot at rest)
    H.block<3, 3>(m, 3) = Eigen::Matrix3d::Identity();
    r.segment<3>(m) = -R_ * (w_.cross(fk_[ii]) + vrel_[ii]) - x_.segment<3>(3);
    noise.segment<3>(m).setConstant(scale * s_.kin_vel_noise * s_.kin_vel_noise);
    m += 3;
    // p_i,z = ground
    H(m, 6 + 3 * i + 2) = 1.0;
    r(m) = s_.ground_height - x_(6 + 3 * i + 2);
    noise(m) = scale * s_.height_noise * s_.height_noise;
    m += 1;
  }
  // ---- per-foot innovation gate: NIS = r_f^T S_ff^-1 r_f against chi^2(7) (a foot that slips, or a contact the
  //      kinematics contradict, is not used this tick; evaluated afresh every tick: no latching) ---------------
  std::array<bool, 2> use{{false, false}};
  for (int i = 0; i < 2; ++i) {
    const auto ii = static_cast<std::size_t>(i);
    if (row0[ii] < 0) continue;
    const auto Hf = H.middleRows(row0[ii], 7);
    Eigen::Matrix<double, 7, 7> Sf = Hf * P_ * Hf.transpose();
    Sf.diagonal() += noise.segment(row0[ii], 7);
    const Eigen::LLT<Eigen::Matrix<double, 7, 7>> lf(Sf);
    if (lf.info() != Eigen::Success) {
      ++status_.decomposition_failures;
      continue;
    }
    const Eigen::Matrix<double, 7, 1> rf = r.segment(row0[ii], 7);
    const double nis = rf.dot(lf.solve(rf));
    status_.nis[ii] = nis;
    status_.max_nis = std::max(status_.max_nis, nis);
    if (!(nis <= s_.gate_chi2)) {
      ++status_.gated[ii];
      continue;
    }
    use[ii] = true;
  }
  // Compact the accepted rows (fixed capacity: no allocation).
  int mu = 0;
  for (int i = 0; i < 2; ++i) {
    const auto ii = static_cast<std::size_t>(i);
    if (!use[ii]) continue;
    if (row0[ii] != mu) {
      H.middleRows(mu, 7) = H.middleRows(row0[ii], 7);
      r.segment(mu, 7) = r.segment(row0[ii], 7);
      noise.segment(mu, 7) = noise.segment(row0[ii], 7);
    }
    mu += 7;
  }
  if (mu > 0) {
    const auto Hm = H.topRows(mu);
    MeasSquare S = Hm * P_ * Hm.transpose();
    S.diagonal() += noise.head(mu);
    // K = P H^T S^-1 via a Cholesky solve (no explicit inverse): K^T = S^-1 (H P).
    const Eigen::LLT<MeasSquare> llt(S);
    if (llt.info() != Eigen::Success) {
      ++status_.decomposition_failures;  // update skipped: the prediction stands
    } else {
      const GainMatrix K = llt.solve(Hm * P_).transpose();
      x_ += K * r.head(mu);
      const Eigen::Matrix<double, 12, 12> IKH = Eigen::Matrix<double, 12, 12>::Identity() - K * Hm;
      // Joseph form (keeps P symmetric positive semi-definite).
      MeasSquare Rm = MeasSquare::Zero(mu, mu);
      Rm.diagonal() = noise.head(mu);
      P_ = IKH * P_ * IKH.transpose() + K * Rm * K.transpose();
    }
  }
  if (!x_.allFinite() || !P_.allFinite()) {  // roll back: never publish (or keep) a non-finite estimate
    x_ = x_backup_;
    P_ = P_backup_;
    return reject("non-finite update");
  }
  for (int i = 0; i < 2; ++i) foot_[static_cast<std::size_t>(i)] = x_.segment<3>(6 + 3 * i);
  a_last_ = a;
  last_t_ns_ = obs.t_ns;
  ++status_.accepted;
  publish(obs);
}

bool KinematicKf::extrapolate(int64_t t_ns, common::RobotState& out) {
  out = st_;  // equal sizes: no allocation
  out.t_ns = t_ns;
  out.measurement_t_ns = last_t_ns_;
  out.extrapolated = true;
  const double dt = 1e-9 * static_cast<double>(t_ns - last_t_ns_);
  if (!status_.initialized || !st_.valid || gap_ || !(dt >= 0.0) || dt > s_.max_extrapolation + 1e-12) {
    out.valid = false;
    ++status_.extrapolation_refusals;
    return false;
  }
  // Held IMU: the orientation advances with the last rate, the base with the last acceleration.
  const Eigen::Vector3d phi = dt * w_;
  const Eigen::Matrix3d R = phi.norm() > 1e-12 ? Eigen::Matrix3d(R_ * Eigen::AngleAxisd(phi.norm(), phi / phi.norm()).toRotationMatrix()) : R_;
  const Eigen::Vector3d p = x_.segment<3>(0) + dt * x_.segment<3>(3) + 0.5 * dt * dt * a_last_;
  const Eigen::Vector3d v = x_.segment<3>(3) + dt * a_last_;
  const double vstd = std::sqrt(P_.diagonal().segment<3>(3).maxCoeff() + s_.accel_noise * s_.accel_noise * dt);
  const Eigen::Index nj = model::RobotModel::kNj;
  out.q.head<3>() = p;
  const Eigen::Quaterniond qb(R);
  out.q.segment<4>(3) << qb.x(), qb.y(), qb.z(), qb.w();
  out.q.tail(nj) += dt * st_.v.tail(nj);
  out.v.head<3>() = R.transpose() * v;
  out.valid = out.q.allFinite() && out.v.allFinite() && vstd <= s_.max_velocity_std;
  status_.last_extrapolation = dt;
  status_.extrapolated_velocity_std = vstd;
  if (out.valid) ++status_.extrapolations;
  else ++status_.extrapolation_refusals;
  return out.valid;
}

void KinematicKf::publish(const common::RobotObservation& obs) {
  st_.t_ns = obs.t_ns;  // the measurement's time stamp (never overwritten by a caller's clock)
  st_.measurement_t_ns = obs.t_ns;
  st_.extrapolated = false;
  st_.q.head<3>() = x_.segment<3>(0);
  const Eigen::Quaterniond qb(R_);
  st_.q.segment<4>(3) << qb.x(), qb.y(), qb.z(), qb.w();  // Pinocchio (x, y, z, w)
  st_.q.tail(model::RobotModel::kNj) = obs.joints.q;
  st_.v.head<3>() = R_.transpose() * x_.segment<3>(3);  // LOCAL linear
  st_.v.segment<3>(3) = w_;                              // LOCAL angular
  st_.v.tail(model::RobotModel::kNj) = obs.joints.dq;
  const double vstd = std::sqrt(P_.diagonal().segment<3>(3).maxCoeff());
  st_.valid = status_.initialized && !gap_ && st_.q.allFinite() && st_.v.allFinite() && vstd <= s_.max_velocity_std;
  status_.valid = st_.valid;
}

}  // namespace hc::estimation
