#include "humanoid_estimation/error_state_ekf.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace hc::estimation {

namespace {
// Error-state blocks.
constexpr int kTh = 0, kV = 3, kP = 6, kD = 9, kBg = 15, kBa = 18;
const Eigen::Vector3d kGravity(0.0, 0.0, -9.81);

Eigen::Matrix3d skew(const Eigen::Vector3d& a) {
  Eigen::Matrix3d S;
  S << 0.0, -a.z(), a.y(), a.z(), 0.0, -a.x(), -a.y(), a.x(), 0.0;
  return S;
}
Eigen::Matrix3d expSO3(const Eigen::Vector3d& phi) {
  const double th = phi.norm();
  if (th < 1e-12) return Eigen::Matrix3d::Identity() + skew(phi);
  return Eigen::AngleAxisd(th, phi / th).toRotationMatrix();
}
// Re-orthonormalize (round-off over many products).
Eigen::Matrix3d orthonormal(const Eigen::Matrix3d& R) { return Eigen::Quaterniond(R).normalized().toRotationMatrix(); }

using Sq = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, 0, ErrorStateEkf::kMaxMeas, ErrorStateEkf::kMaxMeas>;
using Gain = Eigen::Matrix<double, ErrorStateEkf::kNx, Eigen::Dynamic, 0, ErrorStateEkf::kNx, ErrorStateEkf::kMaxMeas>;
}  // namespace

// ---- model functions -------------------------------------------------------------------------------------------
ErrorStateEkf::Nominal ErrorStateEkf::retract(const Nominal& x, const Vector& dx) {
  Nominal y = x;
  y.R = x.R * expSO3(dx.segment<3>(kTh));
  y.v += dx.segment<3>(kV);
  y.p += dx.segment<3>(kP);
  y.d[0] += dx.segment<3>(kD);
  y.d[1] += dx.segment<3>(kD + 3);
  y.bg += dx.segment<3>(kBg);
  y.ba += dx.segment<3>(kBa);
  return y;
}

ErrorStateEkf::Nominal ErrorStateEkf::propagate(const Nominal& x, const Eigen::Vector3d& w_m, const Eigen::Vector3d& f_m,
                                                const Eigen::Vector3d& r_imu, double dt) {
  Nominal y = x;
  const Eigen::Vector3d w = w_m - x.bg;
  const Eigen::Vector3d f = f_m - x.ba - w.cross(w.cross(r_imu));  // specific force at the base origin (w_dot x r neglected)
  const Eigen::Vector3d a = x.R * f + kGravity;
  y.p = x.p + dt * x.v + 0.5 * dt * dt * a;
  y.v = x.v + dt * a;
  y.R = x.R * expSO3(dt * w);
  return y;
}

ErrorStateEkf::Matrix ErrorStateEkf::transition(const Nominal& x, const Eigen::Vector3d& w_m, const Eigen::Vector3d& f_m,
                                                const Eigen::Vector3d& r_imu, double dt) {
  const Eigen::Vector3d w = w_m - x.bg;
  const Eigen::Vector3d f = f_m - x.ba - w.cross(w.cross(r_imu));
  const Eigen::Matrix3d Rf = x.R * skew(f);
  Matrix F = Matrix::Identity();
  F.block<3, 3>(kTh, kTh) = expSO3(dt * w).transpose();
  F.block<3, 3>(kTh, kBg) = -dt * Eigen::Matrix3d::Identity();  // J_r(w dt) ~ I at 500 Hz
  F.block<3, 3>(kV, kTh) = -dt * Rf;
  F.block<3, 3>(kV, kBa) = -dt * x.R;
  F.block<3, 3>(kP, kV) = dt * Eigen::Matrix3d::Identity();
  F.block<3, 3>(kP, kTh) = -0.5 * dt * dt * Rf;
  F.block<3, 3>(kP, kBa) = -0.5 * dt * dt * x.R;
  // Neglected: the centripetal term's dependence on b_g (|w| |r_imu| ~ 0.1 m/s^2 per rad/s), stated in MATHEMATICS §15.
  return F;
}

ErrorStateEkf::FootVector ErrorStateEkf::footMeasurement(const Nominal& x, int i, const Eigen::Vector3d& w_m, const Eigen::Vector3d& fk,
                                                         const Eigen::Matrix3d& Rfk) {
  FootVector h;
  const auto& d = x.d[static_cast<std::size_t>(i)];
  h.head<3>() = x.R.transpose() * (d - x.p);
  h.segment<3>(3) = x.R.transpose() * x.v + (w_m - x.bg).cross(fk);
  h(6) = d.z();
  h.tail<2>() = (Rfk.transpose() * x.R.transpose() * Eigen::Vector3d::UnitZ()).head<2>();  // world vertical in sole axes
  return h;
}

ErrorStateEkf::FootJacobian ErrorStateEkf::footJacobian(const Nominal& x, int i, const Eigen::Vector3d& w_m, const Eigen::Vector3d& fk,
                                                       const Eigen::Matrix3d& Rfk) {
  (void)w_m;
  FootJacobian H = FootJacobian::Zero();
  const auto& d = x.d[static_cast<std::size_t>(i)];
  const Eigen::Matrix3d Rt = x.R.transpose();
  // R^T (d - p): R = R_hat Exp(dtheta) -> R^T = (I - [dtheta]x) R_hat^T
  H.block<3, 3>(0, kTh) = skew(Rt * (d - x.p));
  H.block<3, 3>(0, kP) = -Rt;
  H.block<3, 3>(0, kD + 3 * i) = Rt;
  // R^T v + (w_m - b_g) x fk
  H.block<3, 3>(3, kTh) = skew(Rt * x.v);
  H.block<3, 3>(3, kV) = Rt;
  H.block<3, 3>(3, kBg) = skew(fk);  // -db_g x fk = fk x db_g
  // d_z
  H(6, kD + 3 * i + 2) = 1.0;
  // S^T Rfk^T R^T e_z: R^T e_z = (I - [dtheta]x) R_hat^T e_z = R_hat^T e_z + [R_hat^T e_z]x dtheta
  H.block<2, 3>(7, kTh) = (Rfk.transpose() * skew(Rt * Eigen::Vector3d::UnitZ())).topRows<2>();
  return H;
}

// ---- filter ----------------------------------------------------------------------------------------------------
ErrorStateEkf::ErrorStateEkf(const model::RobotModel& robot, EkfSettings settings) : robot_(robot), s_(settings), data_(robot.model()) {
  const auto& m = robot_.model();
  q_fk_ = pinocchio::neutral(m);  // base at the origin with identity orientation: placements in the base frame
  J_.setZero(6, m.nv);
  if (!m.existFrame("imu_in_pelvis")) throw std::runtime_error("ErrorStateEkf: frame imu_in_pelvis not in the model");
  pinocchio::framesForwardKinematics(m, data_, q_fk_);
  const pinocchio::SE3& X = data_.oMf[m.getFrameId("imu_in_pelvis")];
  R_bi_ = X.rotation();
  r_imu_ = X.translation();
  st_.q.setZero(m.nq);
  st_.v.setZero(m.nv);
  st_.source = common::RobotState::Source::Estimated;
  lin_.H.setZero(kMaxMeas, kNx);
  lin_.noise.setZero(kMaxMeas);
}

void ErrorStateEkf::kinematics(const common::RobotObservation& obs) {
  const auto& m = robot_.model();
  q_fk_.tail(model::RobotModel::kNj) = obs.joints.q;
  pinocchio::computeJointJacobians(m, data_, q_fk_);
  pinocchio::updateFramePlacements(m, data_);
  for (int i = 0; i < 2; ++i) {
    const auto f = robot_.soleFrame(static_cast<model::Side>(i));
    fk_[static_cast<std::size_t>(i)] = data_.oMf[f].translation();
    Rfk_[static_cast<std::size_t>(i)] = data_.oMf[f].rotation();
    J_.setZero();
    pinocchio::getFrameJacobian(m, data_, f, pinocchio::LOCAL_WORLD_ALIGNED, J_);
    vrel_[static_cast<std::size_t>(i)] = J_.topRightCorner(3, model::RobotModel::kNj) * obs.joints.dq;
    wrel_[static_cast<std::size_t>(i)] = J_.bottomRightCorner(3, model::RobotModel::kNj) * obs.joints.dq;
  }
}

bool ErrorStateEkf::observationValid(const common::RobotObservation& obs) const {
  const Eigen::Index nj = model::RobotModel::kNj;
  return obs.joints.q.size() == nj && obs.joints.dq.size() == nj && obs.joints.q.allFinite() && obs.joints.dq.allFinite() &&
         obs.imu.quat_wxyz.allFinite() && obs.imu.gyro.allFinite() && obs.imu.accel.allFinite() &&
         std::abs(obs.imu.quat_wxyz.norm() - 1.0) <= 1e-3;
}

ErrorStateEkf::Nominal ErrorStateEkf::nominal() const {
  Nominal x;
  x.R = R_;
  x.v = v_;
  x.p = p_;
  x.d = d_;
  x.bg = bg_;
  x.ba = ba_;
  return x;
}

void ErrorStateEkf::setNominal(const Nominal& x) {
  R_ = x.R;
  v_ = x.v;
  p_ = x.p;
  d_ = x.d;
  bg_ = x.bg;
  ba_ = x.ba;
}

void ErrorStateEkf::reset(const Eigen::Vector3d& p_b, const Eigen::Vector3d& v_b, const common::RobotObservation& obs) {
  if (!observationValid(obs) || !p_b.allFinite() || !v_b.allFinite())
    throw std::invalid_argument("ErrorStateEkf::reset: invalid observation or initial state");
  const Eigen::Quaterniond qi(obs.imu.quat_wxyz(0), obs.imu.quat_wxyz(1), obs.imu.quat_wxyz(2), obs.imu.quat_wxyz(3));
  R_ = qi.normalized().toRotationMatrix() * R_bi_.transpose();
  bg_.setZero();
  ba_.setZero();
  w_ = R_bi_ * obs.imu.gyro;
  w_m_last_ = w_;
  f_m_last_ = R_bi_ * obs.imu.accel;
  p_ = p_b;
  v_ = v_b;
  kinematics(obs);
  P_.setZero();
  P_.diagonal().segment<3>(kTh) << s_.init_tilt_std * s_.init_tilt_std, s_.init_tilt_std * s_.init_tilt_std, s_.init_yaw_std * s_.init_yaw_std;
  P_.diagonal().segment<3>(kV).setConstant(1e-4);
  P_.diagonal().segment<3>(kP).setConstant(1e-6);
  P_.diagonal().segment<3>(kBg).setConstant(s_.init_gyro_bias_std * s_.init_gyro_bias_std);
  if (!s_.estimate_yaw_rate_bias) P_(kBg + 2, kBg + 2) = 0.0;
  P_.diagonal().segment<3>(kBa).setConstant(s_.init_accel_bias_std * s_.init_accel_bias_std);
  // Feet d_i = p + R fk_i, with the covariance this implies (correlated with p and the orientation).
  for (int i = 0; i < 2; ++i) {
    const auto ii = static_cast<std::size_t>(i);
    d_[ii] = p_ + R_ * fk_[ii];
    Eigen::Matrix<double, 3, kNx> J = Eigen::Matrix<double, 3, kNx>::Zero();
    J.block<3, 3>(0, kTh) = -R_ * skew(fk_[ii]);
    J.block<3, 3>(0, kP).setIdentity();
    const Eigen::Matrix<double, 3, kNx> M = J * P_;
    P_.block<3, kNx>(kD + 3 * i, 0) = M;
    P_.block<kNx, 3>(0, kD + 3 * i) = M.transpose();
    P_.block<3, 3>(kD + 3 * i, kD + 3 * i) = M * J.transpose() + 1e-6 * Eigen::Matrix3d::Identity();
  }
  contact_prev_ = {true, true};
  status_ = EstimatorStatus{};
  status_.initialized = true;
  gap_ = false;
  last_t_ns_ = obs.t_ns;
  publish(obs);
}

void ErrorStateEkf::reject(const char* why) {
  status_.rejected = why;
  ++status_.rejected_count;
  st_.valid = st_.valid && !gap_;
  status_.valid = st_.valid;
}

void ErrorStateEkf::update(const common::RobotObservation& obs, const std::array<double, 2>& confidence) {
  // ---- input checks (as KinematicKf): an unusable observation never touches the filter ---------------------------
  if (!status_.initialized) return reject("not initialized");
  if (!observationValid(obs)) return reject("invalid observation");
  if (obs.t_ns <= last_t_ns_) return reject("non-increasing time stamp");
  const double dt = 1e-9 * static_cast<double>(obs.t_ns - last_t_ns_);
  if (dt > s_.max_dt) {
    gap_ = true;
    st_.valid = false;
    return reject("observation gap");
  }
  backup_x_ = nominal();
  backup_P_ = P_;
  status_.rejected = "";
  std::array<bool, 2> contact{};
  std::array<double, 2> conf{};
  for (int i = 0; i < 2; ++i) {
    const auto ii = static_cast<std::size_t>(i);
    const double c = std::isfinite(confidence[ii]) ? std::clamp(confidence[ii], 0.0, 1.0) : 0.0;
    contact[ii] = c >= s_.min_confidence;
    conf[ii] = c;
  }

  // ---- propagate with the IMU (base axes) -----------------------------------------------------------------------
  const Eigen::Vector3d w_m = R_bi_ * obs.imu.gyro;
  const Eigen::Vector3d f_m = R_bi_ * obs.imu.accel;
  kinematics(obs);
  const Nominal x0 = nominal();
  lin_.Phi = transition(x0, w_m, f_m, r_imu_, dt);
  lin_.Reset.setIdentity();
  setNominal(propagate(x0, w_m, f_m, r_imu_, dt));
  P_ = lin_.Phi * P_ * lin_.Phi.transpose();
  P_.diagonal().segment<3>(kTh).array() += s_.gyro_noise * s_.gyro_noise * dt;
  P_.diagonal().segment<3>(kV).array() += s_.accel_noise * s_.accel_noise * dt;
  P_.diagonal().segment<3>(kP).array() += 0.25 * dt * dt * s_.accel_noise * s_.accel_noise * dt;
  P_.diagonal().segment<3>(kBg).array() += s_.gyro_bias_walk * s_.gyro_bias_walk * dt;
  if (!s_.estimate_yaw_rate_bias) {  // b_g,z not estimated: no covariance, no correction
    P_.row(kBg + 2).setZero();
    P_.col(kBg + 2).setZero();
  }
  P_.diagonal().segment<3>(kBa).array() += s_.accel_bias_walk * s_.accel_bias_walk * dt;
  for (int i = 0; i < 2; ++i) {
    const auto ii = static_cast<std::size_t>(i);
    const double sf = contact[ii] ? s_.foot_noise_stance : s_.foot_noise_swing;
    P_.diagonal().segment<3>(kD + 3 * i).array() += sf * sf * dt;
    if (contact[ii] && !contact_prev_[ii]) {
      // Touchdown: the foot restarts at p + R fk_i with the covariance this implies (its swing estimate is meaningless).
      d_[ii] = p_ + R_ * fk_[ii];
      P_.block<3, kNx>(kD + 3 * i, 0).setZero();
      P_.block<kNx, 3>(0, kD + 3 * i).setZero();
      Eigen::Matrix<double, 3, kNx> J = Eigen::Matrix<double, 3, kNx>::Zero();
      J.block<3, 3>(0, kTh) = -R_ * skew(fk_[ii]);
      J.block<3, 3>(0, kP).setIdentity();
      lin_.Reset.block<3, kNx>(kD + 3 * i, 0) = J;  // diagnostics (D-055): the foot's error after the re-initialization
      const Eigen::Matrix<double, 3, kNx> M = J * P_;
      P_.block<3, kNx>(kD + 3 * i, 0) = M;
      P_.block<kNx, 3>(0, kD + 3 * i) = M.transpose();
      P_.block<3, 3>(kD + 3 * i, kD + 3 * i) = M * J.transpose() + (s_.kin_pos_noise * s_.kin_pos_noise) * Eigen::Matrix3d::Identity();
    }
  }
  contact_prev_ = contact;
  w_ = w_m - bg_;

  // ---- measurement rows: nf per stance foot (7, or 9 with the flat-sole rows; + 3 optional IMU orientation rows) --
  const int nf = s_.sole_flat_noise > 0.0 ? kFootRows : 7;
  MeasMatrix& H = lin_.H;
  MeasVector& noise = lin_.noise;
  H.setZero(kMaxMeas, kNx);
  noise.setZero(kMaxMeas);
  MeasVector r(kMaxMeas);
  r.setZero();
  std::array<int, 2> row0{{-1, -1}};
  int m = 0;
  const Nominal xp = nominal();
  for (int i = 0; i < 2; ++i) {
    const auto ii = static_cast<std::size_t>(i);
    status_.nis[ii] = 0.0;
    if (!contact[ii]) continue;
    row0[ii] = m;
    FootVector y;
    y << fk_[ii], -vrel_[ii], s_.ground_height, 0.0, 0.0;
    const FootVector res = y - footMeasurement(xp, i, w_m, fk_[ii], Rfk_[ii]);
    const FootJacobian Hf = footJacobian(xp, i, w_m, fk_[ii], Rfk_[ii]);
    r.segment(m, nf) = res.head(nf);
    H.middleRows(m, nf) = Hf.topRows(nf);
    const double scale = 1.0 / conf[ii];
    noise.segment<3>(m).setConstant(scale * s_.kin_pos_noise * s_.kin_pos_noise);
    noise.segment<3>(m + 3).setConstant(scale * s_.kin_vel_noise * s_.kin_vel_noise);
    noise(m + 6) = scale * s_.height_noise * s_.height_noise;
    if (nf == kFootRows) noise.segment<2>(m + 7).setConstant(scale * s_.sole_flat_noise * s_.sole_flat_noise);
    // Rolling foot (D-056): angular rate of the sole = base rate (bias-corrected) + leg contribution, base axes.
    const double roll = ((w_m - bg_) + wrel_[ii]).norm();
    if (roll > s_.roll_rate_threshold) {
      ++rolling_ticks_[ii];
      noise.segment<3>(m + 3).array() += (roll * s_.roll_lever) * (roll * s_.roll_lever);
      if (nf == kFootRows) noise.segment<2>(m + 7).setConstant(1e2);  // flat-sole rows carry no information while it rolls
    }
    m += nf;
  }
  // Per-foot innovation gate (as KinematicKf; evaluated afresh every tick).
  std::array<bool, 2> use{{false, false}};
  for (int i = 0; i < 2; ++i) {
    const auto ii = static_cast<std::size_t>(i);
    if (row0[ii] < 0) continue;
    using FootSq = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, 0, kFootRows, kFootRows>;
    using FootRes = Eigen::Matrix<double, Eigen::Dynamic, 1, 0, kFootRows, 1>;
    FootSq Sf = H.middleRows(row0[ii], nf) * P_ * H.middleRows(row0[ii], nf).transpose();
    Sf.diagonal() += noise.segment(row0[ii], nf);
    const Eigen::LLT<FootSq> lf(Sf);
    if (lf.info() != Eigen::Success) {
      ++status_.decomposition_failures;
      continue;
    }
    const FootRes rf = r.segment(row0[ii], nf);
    const double nis = rf.dot(lf.solve(rf));
    status_.nis[ii] = nis;
    status_.max_nis = std::max(status_.max_nis, nis);
    if (!(nis <= s_.gate_chi2)) {
      ++status_.gated[ii];
      continue;
    }
    use[ii] = true;
  }
  int mu = 0;
  for (int i = 0; i < 2; ++i) {
    const auto ii = static_cast<std::size_t>(i);
    if (!use[ii]) continue;
    if (row0[ii] != mu) {
      H.middleRows(mu, nf) = H.middleRows(row0[ii], nf);
      r.segment(mu, nf) = r.segment(row0[ii], nf);
      noise.segment(mu, nf) = noise.segment(row0[ii], nf);
    }
    mu += nf;
  }
  if (s_.imu_orientation_noise > 0.0) {  // experiments: the IMU quaternion as a measurement of R (body-frame residual)
    const Eigen::Quaterniond qi(obs.imu.quat_wxyz(0), obs.imu.quat_wxyz(1), obs.imu.quat_wxyz(2), obs.imu.quat_wxyz(3));
    const Eigen::Matrix3d Rm = qi.normalized().toRotationMatrix() * R_bi_.transpose();
    const Eigen::AngleAxisd e(Eigen::Matrix3d(R_.transpose() * Rm));
    H.middleRows<3>(mu).setZero();
    H.block<3, 3>(mu, kTh).setIdentity();
    r.segment<3>(mu) = e.angle() * e.axis();
    noise.segment<3>(mu).setConstant(s_.imu_orientation_noise * s_.imu_orientation_noise);
    mu += 3;
  }
  if (s_.imu_yaw_noise > 0.0) {  // the IMU quaternion's heading only: e_z^T (world) of Log(R_hat^T R_m) ~ world yaw error
    const Eigen::Quaterniond qi(obs.imu.quat_wxyz(0), obs.imu.quat_wxyz(1), obs.imu.quat_wxyz(2), obs.imu.quat_wxyz(3));
    const Eigen::Matrix3d Rm = qi.normalized().toRotationMatrix() * R_bi_.transpose();
    const double yaw_m = std::atan2(Rm(1, 0), Rm(0, 0)), yaw_e = std::atan2(R_(1, 0), R_(0, 0));
    // d yaw / d dtheta (body-frame error) = e_z^T R_hat (small tilt: the world-z component of the body rotation)
    H.middleRows<1>(mu).setZero();
    H.block<1, 3>(mu, kTh) = R_.row(2);
    r(mu) = std::remainder(yaw_m - yaw_e, 2.0 * M_PI);
    noise(mu) = s_.imu_yaw_noise * s_.imu_yaw_noise;
    mu += 1;
  }
  lin_.rows = mu;
  if (mu > 0) {
    const auto Hm = H.topRows(mu);
    Sq S = Hm * P_ * Hm.transpose();
    S.diagonal() += noise.head(mu);
    const Eigen::LLT<Sq> llt(S);
    if (llt.info() != Eigen::Success) {
      ++status_.decomposition_failures;  // update skipped: the prediction stands
    } else {
      const Gain K = llt.solve(Hm * P_).transpose();  // K = P H^T S^-1 (no explicit inverse)
      const Vector dx = K * r.head(mu);
      const Matrix IKH = Matrix::Identity() - K * Hm;
      Sq Rm = Sq::Zero(mu, mu);
      Rm.diagonal() = noise.head(mu);
      P_ = IKH * P_ * IKH.transpose() + K * Rm * K.transpose();  // Joseph form
      setNominal(retract(nominal(), dx));
      // (Covariance reset Jacobian I - [dtheta/2]x neglected: |dtheta| << 1 per update.)
    }
  }
  R_ = orthonormal(R_);
  w_ = w_m - bg_;
  if (!R_.allFinite() || !v_.allFinite() || !p_.allFinite() || !bg_.allFinite() || !ba_.allFinite() || !d_[0].allFinite() ||
      !d_[1].allFinite() || !P_.allFinite()) {
    setNominal(backup_x_);
    P_ = backup_P_;
    return reject("non-finite update");
  }
  P_ = 0.5 * (P_ + P_.transpose());
  w_m_last_ = w_m;
  f_m_last_ = f_m;
  last_t_ns_ = obs.t_ns;
  ++status_.accepted;
  publish(obs);
}

bool ErrorStateEkf::extrapolate(int64_t t_ns, common::RobotState& out) {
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
  const Nominal x0 = nominal();
  const Nominal x1 = propagate(x0, w_m_last_, f_m_last_, r_imu_, dt);
  const Matrix F = transition(x0, w_m_last_, f_m_last_, r_imu_, dt);
  Matrix Pp = F * P_ * F.transpose();
  Pp.diagonal().segment<3>(kTh).array() += s_.gyro_noise * s_.gyro_noise * dt;
  Pp.diagonal().segment<3>(kV).array() += s_.accel_noise * s_.accel_noise * dt;
  const double vstd = std::sqrt(Pp.diagonal().segment<3>(kV).maxCoeff());
  const Eigen::Index nj = model::RobotModel::kNj;
  out.q.head<3>() = x1.p;
  const Eigen::Quaterniond qb(x1.R);
  out.q.segment<4>(3) << qb.x(), qb.y(), qb.z(), qb.w();
  out.q.tail(nj) += dt * st_.v.tail(nj);  // joints advanced by their last velocities (<= max_extrapolation)
  out.v.head<3>() = x1.R.transpose() * x1.v;
  out.v.segment<3>(3) = w_m_last_ - bg_;
  out.valid = out.q.allFinite() && out.v.allFinite() && vstd <= s_.max_velocity_std;
  status_.last_extrapolation = dt;
  status_.extrapolated_velocity_std = vstd;
  if (out.valid) ++status_.extrapolations;
  else ++status_.extrapolation_refusals;
  return out.valid;
}

void ErrorStateEkf::publish(const common::RobotObservation& obs) {
  st_.t_ns = obs.t_ns;
  st_.measurement_t_ns = obs.t_ns;
  st_.extrapolated = false;
  st_.q.head<3>() = p_;
  const Eigen::Quaterniond qb(R_);
  st_.q.segment<4>(3) << qb.x(), qb.y(), qb.z(), qb.w();  // Pinocchio (x, y, z, w)
  st_.q.tail(model::RobotModel::kNj) = obs.joints.q;
  st_.v.head<3>() = R_.transpose() * v_;  // LOCAL linear
  st_.v.segment<3>(3) = w_;               // LOCAL angular, bias-corrected
  st_.v.tail(model::RobotModel::kNj) = obs.joints.dq;
  const double vstd = std::sqrt(P_.diagonal().segment<3>(kV).maxCoeff());
  st_.valid = status_.initialized && !gap_ && st_.q.allFinite() && st_.v.allFinite() && vstd <= s_.max_velocity_std;
  status_.valid = st_.valid;
}

}  // namespace hc::estimation
