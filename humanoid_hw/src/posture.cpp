#include "humanoid_hw/posture.hpp"

#include "humanoid_common/config.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace hc::hw {

namespace {
void require(bool ok, const std::string& what) {
  if (!ok) throw std::invalid_argument(what);
}
// The quintic 10 s^3 - 15 s^4 + 6 s^5: its largest slope 15/8 (s = 1/2), its largest curvature 10 sqrt(3) / 3.
constexpr double kQuinticSlope = 1.875, kQuinticCurvature = 5.773502691896258;
void damping(int n, double kd, const common::JointState& joints, bool have_state, common::MotorCommand& cmd) {
  for (int j = 0; j < n; ++j) {
    cmd.q_des(j) = have_state ? joints.q(j) : 0.0;  // unused with kp 0
    cmd.dq_des(j) = 0.0;
    cmd.kp(j) = 0.0;
    cmd.kd(j) = kd;
    cmd.tau_ff(j) = 0.0;
  }
}
}  // namespace

void validatePostureSettings(const PostureSettings& s, int n) {
  require(s.kp.size() == n && s.kd.size() == n && s.tau_max.size() == n && s.target.size() == n, "posture: kp, kd, tau_max and target need one value per joint");
  for (int j = 0; j < n; ++j) {
    require(s.kp(j) >= 0.0 && s.kp(j) <= kPostureKpCap, "posture: kp of joint " + std::to_string(j) + " outside [0, " + std::to_string(kPostureKpCap) + "]");
    require(s.kd(j) > 0.0 && s.kd(j) <= kPostureKdCap, "posture: kd of joint " + std::to_string(j) + " outside (0, " + std::to_string(kPostureKdCap) + "]");
    require(s.tau_max(j) > 0.0, "posture: tau_max must be positive");
    require(std::isfinite(s.target(j)), "posture: target not finite");
  }
  require(s.kd_damping > 0.0 && s.kd_damping <= 3.0, "posture: kd_damping outside (0, 3]");
  require(s.ramp_s > 0.0 && s.v_ref_max > 0.0 && s.a_ref_max > 0.0 && s.max_travel > 0.0, "posture: ramp_s, v_ref_max, a_ref_max, max_travel must be positive");
  require(s.e_pause > 0.0 && s.e_abort > s.e_pause && s.lag_speed > 0.0, "posture: need 0 < e_pause < e_abort and lag_speed > 0");
  require(s.v_abort > 0.0 && s.tau_rate_max > 0.0 && s.hold_s > 0.0 && s.abort_damping_s > 0.0 && s.max_state_age > 0.0, "posture: bounds must be positive");
  require(s.settled_error > 0.0 && s.settled_speed > 0.0 && s.settled_filter_s > 0.0, "posture: settled bounds must be positive");
}

PostureSettings loadPostureSettings(const std::string& path, const std::vector<std::string>& joints, const Eigen::VectorXd& target) {
  const common::Config c = common::Config::fromFile(path);
  PostureSettings s;
  const auto n = static_cast<Eigen::Index>(joints.size());
  s.kp.resize(n), s.kd.resize(n), s.tau_max.resize(n);
  for (Eigen::Index j = 0; j < n; ++j) {
    const std::string& name = joints[static_cast<std::size_t>(j)];
    s.kp(j) = c.getDouble("posture.kp_" + name);
    s.kd(j) = c.getDouble("posture.kd_" + name);
    s.tau_max(j) = c.getDouble("posture.tau_max_" + name);
  }
  s.target = target;
  s.kd_damping = c.getDouble("posture.kd_damping", s.kd_damping);
  s.ramp_s = c.getDouble("posture.ramp_s", s.ramp_s);
  s.v_ref_max = c.getDouble("posture.v_ref_max", s.v_ref_max);
  s.a_ref_max = c.getDouble("posture.a_ref_max", s.a_ref_max);
  s.max_travel = c.getDouble("posture.max_travel", s.max_travel);
  s.e_pause = c.getDouble("posture.e_pause", s.e_pause);
  s.lag_speed = c.getDouble("posture.lag_speed", s.lag_speed);
  s.e_abort = c.getDouble("posture.e_abort", s.e_abort);
  s.v_abort = c.getDouble("posture.v_abort", s.v_abort);
  s.tau_rate_max = c.getDouble("posture.tau_rate_max", s.tau_rate_max);
  s.hold_s = c.getDouble("posture.hold_s", s.hold_s);
  s.abort_damping_s = c.getDouble("posture.abort_damping_s", s.abort_damping_s);
  s.settled_error = c.getDouble("posture.settled_error", s.settled_error);
  s.settled_speed = c.getDouble("posture.settled_speed", s.settled_speed);
  s.settled_filter_s = c.getDouble("posture.settled_filter_s", s.settled_filter_s);
  validatePostureSettings(s, static_cast<int>(n));
  return s;
}

JointTestSettings loadJointTestSettings(const std::string& path, const std::vector<std::string>& joints, const std::string& joint, JointTestSettings::Kind kind) {
  const common::Config c = common::Config::fromFile(path);
  JointTestSettings s;
  s.kind = kind;
  for (std::size_t j = 0; j < joints.size(); ++j)
    if (joints[j] == joint) s.joint = static_cast<int>(j);
  if (s.joint < 0) throw std::invalid_argument("joint test: no joint " + joint);
  s.amplitude = c.getDouble("joint_test.amplitude", s.amplitude);
  s.pulse_s = c.getDouble("joint_test.pulse_s", s.pulse_s);
  s.rest_s = c.getDouble("joint_test.rest_s", s.rest_s);
  s.step = c.getDouble("joint_test.step", s.step);
  s.step_s = c.getDouble("joint_test.step_s", s.step_s);
  s.kp = c.getDouble("joint_test.kp", s.kp);
  s.kd = c.getDouble("joint_test.kd", s.kd);
  s.tau_max = c.getDouble("joint_test.tau_max", s.tau_max);
  s.max_motion = c.getDouble("joint_test.max_motion", s.max_motion);
  s.v_abort = c.getDouble("joint_test.v_abort", s.v_abort);
  s.kd_damping = c.getDouble("joint_test.kd_damping", s.kd_damping);
  s.abort_damping_s = c.getDouble("joint_test.abort_damping_s", s.abort_damping_s);
  validateJointTestSettings(s, static_cast<int>(joints.size()));
  return s;
}

PostureReference::PostureReference(const Eigen::VectorXd& q0, const Eigen::VectorXd& q1, double v_max, double a_max) : q0_(q0), delta_(q1 - q0) {
  // One duration for all joints: the slowest joint's, from both bounds (at least 0.5 s).
  duration_ = 0.5;
  for (Eigen::Index j = 0; j < delta_.size(); ++j) {
    const double d = std::abs(delta_(j));
    duration_ = std::max({duration_, kQuinticSlope * d / v_max, std::sqrt(kQuinticCurvature * d / a_max)});
  }
}

void PostureReference::at(double tau, Eigen::VectorXd& q, Eigen::VectorXd& dq) const {
  const double s = std::clamp(tau / duration_, 0.0, 1.0), s2 = s * s, s3 = s2 * s;
  const double p = s3 * (10.0 - 15.0 * s + 6.0 * s2), dp = 30.0 * s2 * (1.0 - 2.0 * s + s2) / duration_;
  q = q0_ + p * delta_;
  dq = dp * delta_;
}

const char* postureName(PosturePhase p) {
  switch (p) {
    case PosturePhase::Ramp: return "ramp";
    case PosturePhase::Move: return "move";
    case PosturePhase::Hold: return "hold";
    case PosturePhase::Damping: return "damping";
    case PosturePhase::Ended: return "ended";
  }
  return "?";
}

PostureSession::PostureSession(PostureSettings s, const Eigen::VectorXd& start) : s_(std::move(s)), start_(start) {
  const int n = static_cast<int>(start.size());
  validatePostureSettings(s_, n);
  if (!start.allFinite()) throw std::invalid_argument("posture: start posture not finite");
  Eigen::Index worst = 0;
  const double travel = (s_.target - start).cwiseAbs().maxCoeff(&worst);
  if (travel > s_.max_travel)
    throw std::invalid_argument("posture: joint " + std::to_string(worst) + " is " + std::to_string(travel) + " rad from its target (at most " + std::to_string(s_.max_travel) + ")");
  ref_ = PostureReference(start, s_.target, s_.v_ref_max, s_.a_ref_max);
  q_ref_ = start;
  dq_ref_.setZero(n);
  kp_.setZero(n);
  kd_ = Eigen::VectorXd::Constant(n, s_.kd_damping);
  tau_.setZero(n);
  q_ref_prev_ = q_ref_, dq_ref_prev_ = dq_ref_, kp_prev_ = kp_, kd_prev_ = kd_;
  e_.setZero(n), before_.setZero(n), dq_per_tau_.setZero(n), dq_filtered_.setZero(n);
}

void PostureSession::fault(const char* why) {
  phase_ = PosturePhase::Damping;
  t_phase_ = t_prev_;
  aborted_ = true;
  settled_ = false;
  reason_ = why;
}

void PostureSession::tick(double t, bool have_state, double state_age, bool motor_fault, const common::JointState& joints, common::MotorCommand& cmd) {
  const int n = static_cast<int>(start_.size());
  if (t0_ < 0.0) t0_ = t_prev_ = t_phase_ = t;
  const double dt = std::max(0.0, t - t_prev_);
  t_prev_ = t;
  if (phase_ == PosturePhase::Ended) return damping(n, s_.kd_damping, joints, have_state, cmd);
  if (phase_ == PosturePhase::Damping) {
    if (t - t_phase_ >= s_.abort_damping_s) phase_ = PosturePhase::Ended;
    return damping(n, s_.kd_damping, joints, have_state, cmd);
  }
  // Supervision of the measurements first: without a fresh, healthy state nothing else can be judged.
  if (!have_state || !(state_age <= s_.max_state_age)) return fault("no fresh state"), damping(n, s_.kd_damping, joints, have_state, cmd);
  if (motor_fault) return fault("a motor reports a fault code"), damping(n, s_.kd_damping, joints, have_state, cmd);
  if (!(joints.dq.cwiseAbs().maxCoeff() <= s_.v_abort)) return fault("a joint moves too fast"), damping(n, s_.kd_damping, joints, have_state, cmd);

  if (phase_ == PosturePhase::Ramp) {  // the gains rise at the start posture; nothing moves the reference
    const double a = std::min(1.0, (t - t_phase_) / s_.ramp_s), w = a * a * (3.0 - 2.0 * a);
    kp_ = w * s_.kp;
    kd_ = Eigen::VectorXd::Constant(n, s_.kd_damping) + w * (s_.kd - Eigen::VectorXd::Constant(n, s_.kd_damping));
    q_ref_ = start_;
    dq_ref_.setZero();
    if (a >= 1.0) phase_ = PosturePhase::Move, t_phase_ = t, tau_ref_ = 0.0, rate_ = 0.0;
  } else if (phase_ == PosturePhase::Move) {
    // The reference waits for the robot: its rate falls towards 0 while a joint falls further behind (further than e_pause
    // from the reference and its error growing faster than lag_speed: sign(e) (dq_ref - dq)), and rises back towards 1
    // otherwise, at most 2 per s either way (so that dq_ref changes smoothly). A steady error does not stop it.
    bool lagging = false;
    for (Eigen::Index j = 0; j < q_ref_.size() && !lagging; ++j) {
      const double e = q_ref_(j) - joints.q(j);
      lagging = std::abs(e) > s_.e_pause && (e > 0.0 ? 1.0 : -1.0) * (dq_ref_(j) - joints.dq(j)) > s_.lag_speed;
    }
    rate_ += std::clamp((lagging ? 0.0 : 1.0) - rate_, -2.0 * dt, 2.0 * dt);
    tau_ref_ = std::min(ref_.duration(), tau_ref_ + rate_ * dt);
    ref_.at(tau_ref_, q_ref_, dq_per_tau_);
    dq_ref_ = rate_ * dq_per_tau_;
    kp_ = s_.kp;
    kd_ = s_.kd;
    if (tau_ref_ >= ref_.duration()) phase_ = PosturePhase::Hold, t_phase_ = t, q_ref_ = s_.target, dq_ref_.setZero();
  } else {  // Hold
    q_ref_ = s_.target;
    dq_ref_.setZero();
    if (t - t_phase_ >= s_.hold_s) {
      phase_ = PosturePhase::Ended;
      reason_ = "the hold time is over";
    }
  }
  // The torque the motors will produce from this command at the measured state, and its supervision.
  e_ = q_ref_ - joints.q;
  max_error_ = e_.cwiseAbs().maxCoeff();
  tau_ = kp_.cwiseProduct(e_) + kd_.cwiseProduct(dq_ref_ - joints.dq);
  if (max_error_ > s_.e_abort) return fault("a joint is too far from its reference"), damping(n, s_.kd_damping, joints, have_state, cmd);
  if (((tau_.cwiseAbs() - s_.tau_max).array() > 0.0).any()) return fault("a predicted torque exceeds its bound"), damping(n, s_.kd_damping, joints, have_state, cmd);
  if (have_tau_ && dt > 0.0) {  // the last tick's command at this tick's state: only what the command changed differs
    before_ = kp_prev_.cwiseProduct(q_ref_prev_ - joints.q) + kd_prev_.cwiseProduct(dq_ref_prev_ - joints.dq);
    if ((tau_ - before_).cwiseAbs().maxCoeff() / dt > s_.tau_rate_max) return fault("the commanded torque changes too fast"), damping(n, s_.kd_damping, joints, have_state, cmd);
  }
  q_ref_prev_ = q_ref_, dq_ref_prev_ = dq_ref_, kp_prev_ = kp_, kd_prev_ = kd_;
  have_tau_ = true;
  dq_filtered_ += (dt / (s_.settled_filter_s + dt)) * (joints.dq - dq_filtered_);
  settled_ = phase_ == PosturePhase::Hold && (s_.target - joints.q).cwiseAbs().maxCoeff() <= s_.settled_error && dq_filtered_.cwiseAbs().maxCoeff() <= s_.settled_speed;
  cmd.q_des = q_ref_;
  cmd.dq_des = dq_ref_;
  cmd.kp = kp_;
  cmd.kd = kd_;
  cmd.tau_ff.setZero(n);
}

void validateJointTestSettings(const JointTestSettings& s, int n) {
  require(s.joint >= 0 && s.joint < n, "joint test: no such joint");
  require(s.amplitude > 0.0 && s.amplitude <= 3.0, "joint test: amplitude outside (0, 3] N m");
  require(s.pulse_s > 0.0 && s.pulse_s <= 0.5 && s.rest_s > 0.0 && s.step_s > 0.0, "joint test: times");
  require(s.step > 0.0 && s.step <= 0.1, "joint test: step outside (0, 0.1] rad");
  require(s.kp > 0.0 && s.kp <= 20.0 && s.kd > 0.0 && s.kd <= 3.0, "joint test: kp outside (0, 20] or kd outside (0, 3]");
  require(s.tau_max > 0.0 && s.tau_max <= 10.0, "joint test: tau_max outside (0, 10] N m");
  require(s.max_motion > 0.0 && s.max_motion <= 0.5, "joint test: max_motion outside (0, 0.5] rad");
  require(s.v_abort > 0.0, "joint test: v_abort must be positive");
  require(s.kd_damping > 0.0 && s.kd_damping <= 3.0 && s.abort_damping_s > 0.0 && s.max_state_age > 0.0, "joint test: damping");
}

JointTestSession::JointTestSession(JointTestSettings s, const Eigen::VectorXd& start) : s_(std::move(s)), start_(start) {
  validateJointTestSettings(s_, static_cast<int>(start.size()));
  if (!start.allFinite()) throw std::invalid_argument("joint test: start posture not finite");
}

void JointTestSession::fault(const char* why) {
  phase_ = PosturePhase::Damping;
  aborted_ = true;
  reason_ = why;
}

void JointTestSession::tick(double t, bool have_state, double state_age, bool motor_fault, const common::JointState& joints, common::MotorCommand& cmd) {
  const int n = static_cast<int>(start_.size()), j = s_.joint;
  if (t0_ < 0.0) t0_ = t;
  damping(n, s_.kd_damping, joints, have_state, cmd);  // every joint but the tested one, always
  tau_cmd_ = 0.0;
  if (phase_ == PosturePhase::Ended) return;
  if (phase_ == PosturePhase::Damping) {
    if (t_damp_ <= 0.0) t_damp_ = t;
    if (t - t_damp_ >= s_.abort_damping_s) phase_ = PosturePhase::Ended;
    return;
  }
  if (!have_state || !(state_age <= s_.max_state_age)) return fault("no fresh state");
  if (motor_fault) return fault("a motor reports a fault code");
  if (std::abs(joints.q(j) - start_(j)) > s_.max_motion) return fault("the joint moved too far");
  if (!(joints.dq.cwiseAbs().maxCoeff() <= s_.v_abort)) return fault("a joint moves too fast");
  for (int k = 0; k < n; ++k)
    if (k != j && std::abs(joints.q(k) - start_(k)) > s_.max_motion) return fault("another joint moved");
  const double tt = t - t0_;
  if (s_.kind == JointTestSettings::Kind::Pulse) {
    const double p = s_.pulse_s, r = s_.rest_s;
    const double value = tt < p ? s_.amplitude : tt < p + r ? 0.0 : tt < 2 * p + r ? -s_.amplitude : 0.0;
    if (tt >= 2 * (p + r)) {
      phase_ = PosturePhase::Damping;
      reason_ = "the test is complete";
      return;
    }
    cmd.tau_ff(j) = value;
    tau_cmd_ = value;
    return;
  }
  // Step
  const double r = s_.rest_s, d = s_.step_s;
  if (tt >= r + 2 * d) {
    phase_ = PosturePhase::Damping;
    reason_ = "the test is complete";
    return;
  }
  const double q_des = start_(j) + (tt >= r && tt < r + d ? s_.step : 0.0);
  const double tau = s_.kp * (q_des - joints.q(j)) - s_.kd * joints.dq(j);
  if (std::abs(tau) > s_.tau_max) return fault("the predicted torque exceeds its bound");
  cmd.q_des(j) = q_des;
  cmd.kp(j) = s_.kp;
  cmd.kd(j) = s_.kd;
  tau_cmd_ = tau;
}

}  // namespace hc::hw
