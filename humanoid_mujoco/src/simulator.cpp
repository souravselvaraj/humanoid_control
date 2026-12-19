#include "humanoid_mujoco/simulator.hpp"

#include <Eigen/Geometry>

#include <cmath>
#include <sstream>
#include <stdexcept>

namespace hc::sim {

using common::MotorCommand;
using common::RobotObservation;
constexpr int kNj = StateMap::kNj;

Simulator::Simulator(const std::string& mjcf, const std::string& mesh_dir, const pinocchio::Model& pm,
                     const Eigen::VectorXd& effort, const SimulatorOptions& options)
    : m_(loadModel(mjcf, mesh_dir)), d_(mj_makeData(m_.get())), map_(*m_, pm), effort_(effort), opt_(options), rng_(options.noise_seed != 0 ? options.noise_seed : options.seed) {
  if (!(opt_.timestep > 0.0) || opt_.command_delay < 0.0 || opt_.observation_delay < 0.0)
    throw std::invalid_argument("Simulator: timestep must be > 0 and delays >= 0");
  if (effort_.size() != kNj) throw std::invalid_argument("Simulator: effort must have one entry per joint");
  q_meas_.setZero(kNj);
  dq_meas_.setZero(kNj);
  tau_.setZero(kNj);
  map_.copyArmature(pm, *m_);  // the plant's rotor inertia is the controllers' (RobotModel, D-025)
  for (int j = 0; j < kNj; ++j) {
    if (opt_.armature >= 0.0) m_->dof_armature[map_.mjDof(j)] = opt_.armature;  // deliberate mismatch
    m_->dof_damping[map_.mjDof(j)] = opt_.joint_damping;
    if (opt_.joint_friction > 0.0) m_->dof_frictionloss[map_.mjDof(j)] = opt_.joint_friction;
  }
  if (!opt_.joint_limits)
    for (int j = 0; j < kNj; ++j) m_->jnt_limited[m_->dof_jntid[map_.mjDof(j)]] = 0;  // plant without range limits (experiment)
  m_->opt.timestep = opt_.timestep;
  m_->opt.integrator = opt_.integrator;
  if (opt_.integrator != mjINT_EULER && opt_.integrator != mjINT_IMPLICITFAST && opt_.integrator != mjINT_IMPLICIT)
    throw std::invalid_argument("Simulator: integrator must support mj_step1/mj_step2 (Euler or implicit)");
  for (int s = 0; s < 2; ++s) {
    const char* name = s == 0 ? "left_ankle_roll_link" : "right_ankle_roll_link";
    foot_body_[s] = mj_name2id(m_.get(), mjOBJ_BODY, name);
    if (foot_body_[s] < 0) throw std::runtime_error(std::string("Simulator: no body ") + name);
    const char* sole = s == 0 ? "left_sole" : "right_sole";
    if (!pm.existFrame(sole) || !pm.existFrame(name)) throw std::runtime_error(std::string("Simulator: Pinocchio frame missing: ") + sole);
    // The MJCF body frame equals the URDF link frame (verified in test_model_agreement).
    sole_offset_[s] = (pm.frames[pm.getFrameId(name)].placement.inverse() * pm.frames[pm.getFrameId(sole)].placement).translation();
  }
  if (opt_.friction >= 0.0)
    for (int g = 0; g < m_->ngeom; ++g) {
      const bool foot = m_->geom_type[g] == mjGEOM_SPHERE && (m_->geom_bodyid[g] == foot_body_[0] || m_->geom_bodyid[g] == foot_body_[1]);
      const bool floor = m_->geom_bodyid[g] == 0 && m_->geom_type[g] == mjGEOM_PLANE;
      if (foot || floor) m_->geom_friction[3 * g] = opt_.friction;
    }
  if (!(opt_.mass_scale > 0.0)) throw std::invalid_argument("Simulator: mass_scale must be > 0");
  if (opt_.mass_scale != 1.0) mj_setTotalmass(m_.get(), opt_.mass_scale * mj_getTotalmass(m_.get()));  // masses and inertias
  if (opt_.torso_com_dx != 0.0 || opt_.torso_com_dy != 0.0) {
    const int torso = mj_name2id(m_.get(), mjOBJ_BODY, "torso_link");
    if (torso < 0) throw std::runtime_error("Simulator: no body torso_link");
    m_->body_ipos[3 * torso + 0] += opt_.torso_com_dx;
    m_->body_ipos[3 * torso + 1] += opt_.torso_com_dy;
  }
  {
    // Seeded plant mismatch and sensor biases (separate streams from the measurement noise).
    std::mt19937_64 prng(opt_.seed * 0x9E3779B97F4A7C15ull + 17);
    std::normal_distribution<double> n(0.0, 1.0);
    if (opt_.link_mass_noise > 0.0)
      for (int b = 1; b < m_->nbody; ++b) {
        const double f = std::max(0.5, 1.0 + opt_.link_mass_noise * n(prng));
        m_->body_mass[b] *= f;
        for (int k = 0; k < 3; ++k) m_->body_inertia[3 * b + k] *= f;
      }
    bias_q_.setZero(kNj);
    for (int j = 0; j < kNj; ++j) bias_q_(j) = opt_.bias_q * n(prng);
    if (opt_.bias_q_offset.size() == kNj) bias_q_ += opt_.bias_q_offset;
    else if (opt_.bias_q_offset.size() != 0) throw std::invalid_argument("Simulator: bias_q_offset needs one value per joint");
    for (int i = 0; i < 3; ++i) {
      bias_gyro_(i) = opt_.bias_gyro * n(prng);
      bias_accel_(i) = opt_.bias_accel * n(prng);
      bias_ori_(i) = opt_.bias_orientation * n(prng);
    }
    // Fixed offsets after the draws: the drawn values of a seed do not depend on them.
    bias_gyro_ += opt_.bias_gyro_offset;
    bias_accel_ += opt_.bias_accel_offset;
    bias_ori_ += opt_.bias_orientation_offset;
  }
  bias_gyro0_ = bias_gyro_;
  bias_accel0_ = bias_accel_;
  bias_dq_.setZero(kNj);
  {
    std::mt19937_64 drng(opt_.seed * 0x9E3779B97F4A7C15ull + 29);  // its own: the other draws of a seed do not change
    std::normal_distribution<double> n(0.0, 1.0);
    for (int j = 0; j < kNj; ++j) bias_dq_(j) = opt_.bias_dq * n(drng);
  }
  if (opt_.fixed_base && m_->jnt_type[0] != mjJNT_FREE) throw std::invalid_argument("Simulator: fixed_base needs the base's free joint first");
  if (opt_.rope) {
    if (opt_.fixed_base) throw std::invalid_argument("Simulator: rope and fixed_base exclude each other");
    rope_body_ = mj_name2id(m_.get(), mjOBJ_BODY, opt_.rope_body.c_str());
    if (rope_body_ < 0) throw std::invalid_argument("Simulator: rope body " + opt_.rope_body + " not found");
    if (!(opt_.rope_k > 0.0 && opt_.rope_c >= 0.0 && opt_.rope_max_tension > 0.0 && opt_.rope_anchor_height > 0.0)) throw std::invalid_argument("Simulator: rope parameters");
    for (std::size_t i = 1; i < opt_.rope_lowering.size(); ++i)
      if (!(opt_.rope_lowering[i].first > opt_.rope_lowering[i - 1].first)) throw std::invalid_argument("Simulator: rope_lowering times must increase");
  }
  if (opt_.imu_noise_window < 1 || opt_.imu_noise_window > 100) throw std::invalid_argument("Simulator: imu_noise_window must be 1 to 100");
  if (!(opt_.torque_scale > 0.0)) throw std::invalid_argument("Simulator: torque_scale must be > 0");
  effort_ *= opt_.torque_scale;  // the plant's actuators (the controllers keep the URDF limits)
  if (opt_.mass_scale != 1.0 || opt_.torso_com_dx != 0.0 || opt_.torso_com_dy != 0.0 || opt_.link_mass_noise > 0.0)
    mj_setConst(m_.get(), d_.get());
  imu_site_ = mj_name2id(m_.get(), mjOBJ_SITE, "imu_in_pelvis");
  const int gyro = mj_name2id(m_.get(), mjOBJ_SENSOR, "imu-pelvis-angular-velocity");
  const int accel = mj_name2id(m_.get(), mjOBJ_SENSOR, "imu-pelvis-linear-acceleration");
  if (imu_site_ < 0 || gyro < 0 || accel < 0) throw std::runtime_error("Simulator: pelvis IMU site/sensors not found");
  gyro_adr_ = m_->sensor_adr[gyro];
  accel_adr_ = m_->sensor_adr[accel];
  // Delay lines: at most one command per physics step can be pending per step of delay.
  cmd_queue_.resize(static_cast<std::size_t>(std::ceil(opt_.command_delay / opt_.timestep)) + 2);
  for (auto& tc : cmd_queue_) tc.cmd.resize(kNj);
  obs_delay_steps_ = static_cast<int>(std::lround(opt_.observation_delay / opt_.timestep));
  obs_ring_.resize(static_cast<std::size_t>(obs_delay_steps_) + 2);
  for (auto& o : obs_ring_) o.joints.resize(kNj);
  reset(Eigen::VectorXd::Zero(0), Eigen::VectorXd::Zero(0));
}

void Simulator::reset(const Eigen::VectorXd& q, const Eigen::VectorXd& v) {
  mj_resetData(m_.get(), d_.get());
  if (q.size() == 30 && v.size() == 29) map_.toMujoco(q, v, d_->qpos, d_->qvel);
  mj_forward(m_.get(), d_.get());
  for (int i = 0; i < 7; ++i) base_q0_[static_cast<std::size_t>(i)] = d_->qpos[i];
  if (opt_.rope) {  // the anchor above the attachment point; the taut length carries the whole weight here
    if (opt_.rope_above_com > 0.0) {  // the attachment straight above the centre of mass, in the body's frame
      const Eigen::Vector3d com(d_->subtree_com[0], d_->subtree_com[1], d_->subtree_com[2]), xb(d_->xpos[3 * rope_body_], d_->xpos[3 * rope_body_ + 1], d_->xpos[3 * rope_body_ + 2]);
      const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> Rb(d_->xmat + 9 * rope_body_);
      opt_.rope_offset = Rb.transpose() * (com + Eigen::Vector3d(0.0, 0.0, opt_.rope_above_com) - xb);
    }
    const Eigen::Vector3d p = ropePoint();
    rope_anchor_ = p + Eigen::Vector3d(0.0, 0.0, opt_.rope_anchor_height);
    rope_taut_ = opt_.rope_anchor_height - mj_getTotalmass(m_.get()) * -m_->opt.gravity[2] / opt_.rope_k;
    rope_d_prev_ = -1.0;
    rope_tension_ = 0.0;
  }
  steps_ = 0;
  cmd_head_ = cmd_count_ = 0;
  active_.resize(kNj);  // zero torque, zero gains until the first command arrives
  seq_ = 0;
  rng_.seed(opt_.noise_seed != 0 ? opt_.noise_seed : opt_.seed);  // a reset run reproduces the noise sequence too
  walk_rng_.seed((opt_.noise_seed != 0 ? opt_.noise_seed : opt_.seed) * 0x2545F4914F6CDD1Dull + 101);  // D-057 bias walks
  bias_gyro_ = bias_gyro0_;
  bias_accel_ = bias_accel0_;
  obs_next_ = obs_count_ = 0;
  // Fill the observation delay line with the initial state (a controller starting at t = 0 sees it).
  mj_step1(m_.get(), d_.get());
  RobotObservation o;
  o.joints.resize(kNj);
  for (int j = 0; j < kNj; ++j) {
    o.joints.q(j) = d_->qpos[map_.mjQpos(j)];
    o.joints.dq(j) = d_->qvel[map_.mjDof(j)];
  }
  mju_mat2Quat(o.imu.quat_wxyz.data(), &d_->site_xmat[9 * imu_site_]);
  for (int i = 0; i < 3; ++i) o.imu.gyro(i) = d_->sensordata[gyro_adr_ + i];
  o.imu.accel = Eigen::Vector3d(0, 0, -m_->opt.gravity[2]);
  if (opt_.imu_noise_window > 1) {
    std::normal_distribution<double> nw(0.0, 1.0);
    imu_white_.resize(6, opt_.imu_noise_window);
    for (Eigen::Index c = 0; c < imu_white_.cols(); ++c)
      for (int i = 0; i < 6; ++i) imu_white_(i, c) = nw(rng_);
  }
  rotateImu(o);
  applyBiases(o);  // a biased sensor is biased from the start
  for (auto& slot : obs_ring_) slot = o;
  obs_count_ = obs_ring_.size();
}

void Simulator::setCommand(const MotorCommand& cmd) {
  if (cmd.tau_ff.size() != kNj || cmd.kp.size() != kNj || cmd.kd.size() != kNj || cmd.q_des.size() != kNj || cmd.dq_des.size() != kNj)
    throw std::invalid_argument("Simulator::setCommand: command arrays must have one entry per joint");
  if (cmd_count_ == cmd_queue_.size()) throw std::runtime_error("Simulator::setCommand: command delay line full");
  const std::size_t tail = (cmd_head_ + cmd_count_) % cmd_queue_.size();
  cmd_queue_[tail] = {d_->time + opt_.command_delay, cmd};
  ++cmd_count_;
}

void Simulator::step() {
  // Position and velocity stages at time t (kinematics, gyro, joint state).
  mj_step1(m_.get(), d_.get());
  const double t = d_->time;
  while (cmd_count_ > 0 && cmd_queue_[cmd_head_].t_apply <= t + 1e-12) {
    active_ = cmd_queue_[cmd_head_].cmd;
    cmd_head_ = (cmd_head_ + 1) % cmd_queue_.size();
    --cmd_count_;
  }
  RobotObservation& o = obs_ring_[obs_next_];  // preallocated slot: no allocation per step
  for (int j = 0; j < kNj; ++j) {
    q_meas_(j) = d_->qpos[map_.mjQpos(j)];
    dq_meas_(j) = d_->qvel[map_.mjDof(j)];
  }
  common::motorTorque(active_, q_meas_, dq_meas_, effort_, tau_);
  for (int j = 0; j < kNj; ++j) d_->ctrl[map_.mjActuator(j)] = tau_(j);
  o.joints.q = q_meas_;
  o.joints.dq = dq_meas_;
  mju_mat2Quat(o.imu.quat_wxyz.data(), &d_->site_xmat[9 * imu_site_]);
  for (int i = 0; i < 3; ++i) o.imu.gyro(i) = d_->sensordata[gyro_adr_ + i];
  // Acceleration stage (accelerometer at time t with this torque) and integration to t + dt.
  // The support (fixed_base): a force and torque on the base towards where reset() put it, plus the whole weight. Stiffness
  // 5e4 N/m and 2e3 N m/rad, damping 2e3 N s/m and 100 N m s/rad: about 40 rad/s, damped (32 kg, about 1 kg m^2). (Resetting
  // the base instead would let the robot fall freely within every step: no load on the joints, an accelerometer reading zero.)
  double user_wrench[6] = {0, 0, 0, 0, 0, 0};
  const int base_body = m_->jnt_bodyid[0];
  if (opt_.fixed_base) {
    double* x = d_->xfrc_applied + 6 * base_body;
    for (int i = 0; i < 6; ++i) user_wrench[i] = x[i];
    const Eigen::Quaterniond q(d_->qpos[3], d_->qpos[4], d_->qpos[5], d_->qpos[6]), q0(base_q0_[3], base_q0_[4], base_q0_[5], base_q0_[6]);
    const Eigen::AngleAxisd e(q0 * q.conjugate());
    const Eigen::Vector3d rot = e.angle() * e.axis(), w_world = q * Eigen::Vector3d(d_->qvel[3], d_->qvel[4], d_->qvel[5]);
    const double weight = mj_getTotalmass(m_.get()) * -m_->opt.gravity[2];
    for (int i = 0; i < 3; ++i) {
      x[i] += 5e4 * (base_q0_[static_cast<std::size_t>(i)] - d_->qpos[i]) - 2e3 * d_->qvel[i] + (i == 2 ? weight : 0.0);
      x[3 + i] += 2e3 * rot(i) - 100.0 * w_world(i);
    }
  }
  double rope_user[6] = {0, 0, 0, 0, 0, 0};
  if (opt_.rope) {  // the hoist (see SimulatorOptions::rope): a force at the attachment point, as force and torque about the body's CoM
    double* x = d_->xfrc_applied + 6 * rope_body_;
    for (int i = 0; i < 6; ++i) rope_user[i] = x[i];
    double lowering = 0.0;
    const auto& s = opt_.rope_lowering;
    if (!s.empty()) {
      if (d_->time <= s.front().first) lowering = s.front().second;
      else if (d_->time >= s.back().first) lowering = s.back().second;
      else
        for (std::size_t i = 1; i < s.size(); ++i)
          if (d_->time < s[i].first) {
            const double a = (d_->time - s[i - 1].first) / (s[i].first - s[i - 1].first);
            lowering = (1.0 - a) * s[i - 1].second + a * s[i].second;
            break;
          }
    }
    rope_lowering_now_ = lowering;
    const Eigen::Vector3d p = ropePoint(), r = rope_anchor_ - p;
    const double dist = r.norm(), rate = rope_d_prev_ < 0.0 ? 0.0 : (dist - rope_d_prev_) / m_->opt.timestep;
    rope_d_prev_ = dist;
    rope_tension_ = std::clamp(opt_.rope_k * (dist - (rope_taut_ + lowering)) + opt_.rope_c * rate, 0.0, opt_.rope_max_tension);
    const Eigen::Vector3d f = rope_tension_ * r / dist, com(d_->xipos[3 * rope_body_], d_->xipos[3 * rope_body_ + 1], d_->xipos[3 * rope_body_ + 2]);
    const Eigen::Vector3d tq = (p - com).cross(f);
    for (int i = 0; i < 3; ++i) x[i] += f(i), x[3 + i] += tq(i);
  }
  mj_step2(m_.get(), d_.get());
  if (opt_.fixed_base)
    for (int i = 0; i < 6; ++i) d_->xfrc_applied[6 * base_body + i] = user_wrench[i];
  if (opt_.rope)
    for (int i = 0; i < 6; ++i) d_->xfrc_applied[6 * rope_body_ + i] = rope_user[i];
  for (int i = 0; i < 3; ++i) o.imu.accel(i) = d_->sensordata[accel_adr_ + i];
  o.joints.tau = tau_;
  o.t_ns = static_cast<int64_t>(std::llround(t * 1e9));
  o.seq = ++seq_;
  rotateImu(o);
  // Seeded measurement noise (applied once, at sampling).
  std::normal_distribution<double> n(0.0, 1.0);
  if (opt_.noise_q > 0) for (int j = 0; j < kNj; ++j) o.joints.q(j) += opt_.noise_q * n(rng_);
  if (opt_.noise_dq > 0) for (int j = 0; j < kNj; ++j) o.joints.dq(j) += opt_.noise_dq * n(rng_);
  if (opt_.imu_noise_window > 1) {
    const Eigen::Index c = steps_ % opt_.imu_noise_window;
    for (int i = 0; i < 6; ++i) imu_white_(i, c) = n(rng_);
    const Eigen::Matrix<double, 6, 1> e = imu_white_.rowwise().sum() / std::sqrt(static_cast<double>(opt_.imu_noise_window));
    o.imu.gyro += opt_.noise_gyro * e.head<3>();
    o.imu.accel += opt_.noise_accel * e.tail<3>();
  } else {
    if (opt_.noise_gyro > 0) for (int i = 0; i < 3; ++i) o.imu.gyro(i) += opt_.noise_gyro * n(rng_);
    if (opt_.noise_accel > 0) for (int i = 0; i < 3; ++i) o.imu.accel(i) += opt_.noise_accel * n(rng_);
  }
  if (opt_.noise_orientation > 0) {
    const Eigen::Vector3d e(opt_.noise_orientation * n(rng_), opt_.noise_orientation * n(rng_), opt_.noise_orientation * n(rng_));
    const Eigen::Quaterniond qn(o.imu.quat_wxyz(0), o.imu.quat_wxyz(1), o.imu.quat_wxyz(2), o.imu.quat_wxyz(3));
    const Eigen::Quaterniond qe(Eigen::AngleAxisd(e.norm(), e.norm() > 0 ? Eigen::Vector3d(e.normalized()) : Eigen::Vector3d::UnitX()));
    const Eigen::Quaterniond r = qn * qe;  // body-frame perturbation
    o.imu.quat_wxyz << r.w(), r.x(), r.y(), r.z();
  }
  if (opt_.bias_gyro_walk > 0.0 || opt_.bias_accel_walk > 0.0) {  // D-057: random-walk biases (their own generator)
    std::normal_distribution<double> nw(0.0, 1.0);
    const double sq = std::sqrt(opt_.timestep);
    for (int i = 0; i < 3; ++i) bias_gyro_(i) += opt_.bias_gyro_walk * sq * nw(walk_rng_);
    for (int i = 0; i < 3; ++i) bias_accel_(i) += opt_.bias_accel_walk * sq * nw(walk_rng_);
  }
  applyBiases(o);
  obs_next_ = (obs_next_ + 1) % obs_ring_.size();
  ++steps_;
  if (log_ && steps_ % log_decimation_ == 0) {
    std::fwrite(&d_->time, sizeof(double), 1, log_);
    std::fwrite(d_->qpos, sizeof(double), static_cast<std::size_t>(m_->nq), log_);
  }
}

void Simulator::rotateImu(RobotObservation& o) const {
  const Eigen::Vector3d& r = opt_.imu_rotation_offset;
  if (r.squaredNorm() == 0.0) return;
  const Eigen::Matrix3d Rt = Eigen::AngleAxisd(-r.norm(), r.normalized()).toRotationMatrix();
  o.imu.gyro = (Rt * o.imu.gyro).eval();
  o.imu.accel = (Rt * o.imu.accel).eval();
}

void Simulator::applyBiases(RobotObservation& o) const {
  if (bias_q_.size() == o.joints.q.size()) o.joints.q += bias_q_;
  if (bias_dq_.size() == o.joints.dq.size()) o.joints.dq += bias_dq_;
  o.imu.gyro += bias_gyro_;
  o.imu.accel += bias_accel_;
  if (bias_ori_.squaredNorm() > 0.0) {
    const Eigen::Quaterniond qn(o.imu.quat_wxyz(0), o.imu.quat_wxyz(1), o.imu.quat_wxyz(2), o.imu.quat_wxyz(3));
    const Eigen::Quaterniond r = qn * Eigen::Quaterniond(Eigen::AngleAxisd(bias_ori_.norm(), bias_ori_.normalized()));
    o.imu.quat_wxyz << r.w(), r.x(), r.y(), r.z();
  }
}

void Simulator::jointLimitTorques(Eigen::VectorXd& out) const {
  if (out.size() != kNj) out.resize(kNj);
  out.setZero();
  for (int i = 0; i < d_->nefc; ++i) {
    if (d_->efc_type[i] != mjCNSTR_LIMIT_JOINT) continue;
    const int jnt = d_->efc_id[i];
    for (int j = 0; j < kNj; ++j)
      if (m_->dof_jntid[map_.mjDof(j)] == jnt) {
        // A range limit is unilateral (efc_force >= 0) with a Jacobian of +1 at the lower and -1 at the upper limit: the
        // side from the joint position relative to the range midpoint (no dependence on the Jacobian's storage format).
        const double qj = d_->qpos[m_->jnt_qposadr[jnt]], mid = 0.5 * (m_->jnt_range[2 * jnt] + m_->jnt_range[2 * jnt + 1]);
        out(j) += (qj > mid ? -1.0 : 1.0) * d_->efc_force[i];
        break;
      }
  }
}

void Simulator::advance(double duration) {
  const int64_t n = std::llround(duration / opt_.timestep);
  for (int64_t i = 0; i < n; ++i) step();
}

void Simulator::setExternalWrench(const std::string& body, const Eigen::Matrix<double, 6, 1>& wrench) {
  const int b = mj_name2id(m_.get(), mjOBJ_BODY, body.c_str());
  if (b < 0) throw std::runtime_error("Simulator::setExternalWrench: no body " + body);
  for (int i = 0; i < 6; ++i) d_->xfrc_applied[6 * b + i] = wrench(i);
}

const RobotObservation& Simulator::observe() const {
  // Newest sample is at obs_next_ - 1 (time t - dt after a step); delay by obs_delay_steps_ samples.
  const std::size_t n = obs_ring_.size();
  const std::size_t idx = (obs_next_ + n - 1 - static_cast<std::size_t>(obs_delay_steps_) % n) % n;
  return obs_ring_[idx];
}

Eigen::Vector3d Simulator::ropePoint() const {
  const double* x = d_->xpos + 3 * rope_body_;
  const double* R = d_->xmat + 9 * rope_body_;  // row-major
  Eigen::Vector3d p(x[0], x[1], x[2]);
  for (int i = 0; i < 3; ++i) p(i) += R[3 * i] * opt_.rope_offset(0) + R[3 * i + 1] * opt_.rope_offset(1) + R[3 * i + 2] * opt_.rope_offset(2);
  return p;
}

GroundTruth Simulator::groundTruth() const {
  GroundTruth g;
  g.t = d_->time;
  g.rope_tension = rope_tension_;
  g.rope_lowering = rope_lowering_now_;
  map_.toPinocchio(d_->qpos, d_->qvel, g.q, g.v);
  // Contact wrench on each foot from the ground, about the foot's sole reference point (world axes).
  // The contact normal points from geom[0] to geom[1]; the force on geom[1] is +frame^T f.
  Eigen::Vector3d sole[2];
  for (int s = 0; s < 2; ++s) {
    g.foot_wrench[s].setZero();
    const int b = foot_body_[s];
    const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> R(&d_->xmat[9 * b]);
    sole[s] = Eigen::Vector3d(d_->xpos[3 * b], d_->xpos[3 * b + 1], d_->xpos[3 * b + 2]) + R * sole_offset_[s];
  }
  for (int c = 0; c < d_->ncon; ++c) {
    const mjContact& con = d_->contact[c];
    {  // classify: foot-on-floor or anything else
      const int b0 = con.geom[0] >= 0 ? m_->geom_bodyid[con.geom[0]] : -1, b1 = con.geom[1] >= 0 ? m_->geom_bodyid[con.geom[1]] : -1;
      const bool foot0 = b0 == foot_body_[0] || b0 == foot_body_[1], foot1 = b1 == foot_body_[0] || b1 == foot_body_[1];
      if (!((foot0 && b1 == 0) || (foot1 && b0 == 0))) ++g.other_contacts;
    }
    for (int k = 0; k < 2; ++k) {
      if (con.geom[k] < 0) continue;
      const int body = m_->geom_bodyid[con.geom[k]];
      const int s = body == foot_body_[0] ? 0 : body == foot_body_[1] ? 1 : -1;
      if (s < 0) continue;
      mjtNum f6[6];
      mj_contactForce(m_.get(), d_.get(), c, f6);
      const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> F(con.frame);
      Eigen::Vector3d f = F.transpose() * Eigen::Vector3d(f6[0], f6[1], f6[2]);
      Eigen::Vector3d tau = F.transpose() * Eigen::Vector3d(f6[3], f6[4], f6[5]);
      if (k == 0) {
        f = -f;
        tau = -tau;
      }
      const Eigen::Vector3d p(con.pos[0], con.pos[1], con.pos[2]);
      g.foot_wrench[s].head<3>() += f;
      g.foot_wrench[s].tail<3>() += tau + (p - sole[s]).cross(f);
      ++g.foot_contacts[s];
    }
  }
  return g;
}

std::vector<std::string> Simulator::otherContactPairs() const {
  std::vector<std::string> out;
  auto bodyName = [&](int b) {
    const char* n = mj_id2name(m_.get(), mjOBJ_BODY, b);
    return std::string(n ? n : "world");
  };
  for (int c = 0; c < d_->ncon; ++c) {
    const mjContact& con = d_->contact[c];
    const int b0 = con.geom[0] >= 0 ? m_->geom_bodyid[con.geom[0]] : -1, b1 = con.geom[1] >= 0 ? m_->geom_bodyid[con.geom[1]] : -1;
    const bool foot0 = b0 == foot_body_[0] || b0 == foot_body_[1], foot1 = b1 == foot_body_[0] || b1 == foot_body_[1];
    if ((foot0 && b1 == 0) || (foot1 && b0 == 0)) continue;
    out.push_back(bodyName(b0) + " <-> " + bodyName(b1));
  }
  return out;
}

std::string Simulator::describe() const {
  std::ostringstream os;
  const int floor = mj_name2id(m_.get(), mjOBJ_GEOM, "floor");
  os << "MuJoCo " << mj_versionString() << "; joint friction " << opt_.joint_friction << " N m; joint armature " << (m_->nv > 6 ? m_->dof_armature[6] : 0.0) << " kg m^2; joint damping "
     << (m_->nv > 6 ? m_->dof_damping[6] : 0.0) << " N m s/rad; timestep " << m_->opt.timestep << " s; integrator " << m_->opt.integrator
     << " (0 Euler, 2 implicit, 3 implicitfast); cone " << m_->opt.cone << " (0 pyramidal); floor friction "
     << (floor >= 0 ? m_->geom_friction[3 * floor] : -1.0) << "; command delay " << opt_.command_delay << " s; observation delay "
     << opt_.observation_delay << " s (" << obs_delay_steps_ << " steps; sensing adds one step); noise q " << opt_.noise_q << " dq "
     << opt_.noise_dq << " gyro " << opt_.noise_gyro << " accel " << opt_.noise_accel << " orientation " << opt_.noise_orientation
     << "; seed " << opt_.seed << " (noise stream " << (opt_.noise_seed != 0 ? opt_.noise_seed : opt_.seed) << "); total mass " << mj_getTotalmass(m_.get()) << " kg (mass scale " << opt_.mass_scale
     << "), torso CoM shift (" << opt_.torso_com_dx << ", " << opt_.torso_com_dy << ") m, link mass noise " << opt_.link_mass_noise
     << ", torque scale " << opt_.torque_scale << ", biases q " << opt_.bias_q << " gyro " << opt_.bias_gyro << " accel " << opt_.bias_accel
     << " orientation " << opt_.bias_orientation << "; biases in effect (IMU frame): gyro (" << bias_gyro_.transpose() << ") rad/s, accel ("
     << bias_accel_.transpose() << ") m/s^2, IMU triads rotated by (" << opt_.imu_rotation_offset.transpose() << ") rad, noise window " << opt_.imu_noise_window << ", joint velocities " << opt_.bias_dq << " rad/s, orientation (" << bias_ori_.transpose() << ") rad, joints max |" << bias_q_.cwiseAbs().maxCoeff() << "| rad";
  if (opt_.rope) {
    os << "; HOIST on " << opt_.rope_body << " at (" << opt_.rope_offset.transpose() << ") m, anchor " << opt_.rope_anchor_height << " m above it, k " << opt_.rope_k
       << " N/m, c " << opt_.rope_c << " N s/m, tension at most " << opt_.rope_max_tension << " N, lowering";
    for (const auto& [t, l] : opt_.rope_lowering) os << " " << t << " s: " << l << " m";
  }
  return os.str();
}

void Simulator::openLog(const std::string& path, int decimation) {
  closeLog();
  log_ = std::fopen(path.c_str(), "wb");
  if (!log_) throw std::runtime_error("Simulator::openLog: cannot open " + path);
  log_decimation_ = decimation > 0 ? decimation : 1;
  const char magic[8] = {'H', 'C', 'Q', 'P', 'O', 'S', '1', '\n'};
  std::fwrite(magic, 1, sizeof(magic), log_);
  const auto nq = static_cast<int32_t>(m_->nq);
  std::fwrite(&nq, sizeof(nq), 1, log_);
}

void Simulator::closeLog() {
  if (log_) std::fclose(log_);
  log_ = nullptr;
}

}  // namespace hc::sim
