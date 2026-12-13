#include "humanoid_safety/safety_supervisor.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

namespace hc::safety {

const char* toString(Mode m) {
  switch (m) {
    case Mode::Nominal: return "nominal";
    case Mode::Degraded: return "degraded";
    case Mode::Fallback: return "fallback";
    case Mode::Damping: return "damping";
  }
  return "?";
}

namespace {
bool finite(const Eigen::VectorXd& v) { return v.allFinite(); }
}  // namespace

SafetySupervisor::SafetySupervisor(const Eigen::VectorXd& effort, const Eigen::VectorXd& q_min, const Eigen::VectorXd& q_max,
                                   const Eigen::VectorXd& v_max, SafetySettings settings)
    : effort_(effort), q_min_(q_min), q_max_(q_max), v_max_(v_max), s_(settings) {
  q_hold_.setZero(effort_.size());
  last_tau_ff_.setZero(effort_.size());
}

void SafetySupervisor::reset() {
  st_ = SafetyStatus{};
  have_last_ = false;
}

void SafetySupervisor::escalate(double now, Mode m, std::uint32_t cause, const common::RobotObservation& obs) {
  if (static_cast<int>(m) <= static_cast<int>(st_.mode)) {
    st_.latched |= cause;
    return;
  }
  if (m == Mode::Fallback) q_hold_ = obs.joints.q;  // hold the posture at the transition
  st_.mode = m;
  st_.latched |= cause;
  st_.transition_time = now;
}

void SafetySupervisor::apply(double now, const common::RobotObservation& obs, const common::RobotState& state,
                             const ControllerHealth& health, common::MotorCommand& cmd) {
  std::uint32_t f = 0;
  // ---- sensors -------------------------------------------------------------------------------------------
  const bool sensors_ok = finite(obs.joints.q) && finite(obs.joints.dq) && obs.imu.quat_wxyz.allFinite() && obs.imu.gyro.allFinite() &&
                          obs.imu.accel.allFinite() && std::abs(obs.imu.quat_wxyz.norm() - 1.0) < 1e-3;
  if (!sensors_ok) f |= kSensorInvalid;
  if (now - 1e-9 * static_cast<double>(obs.t_ns) > s_.max_observation_age) f |= kSensorStale;
  // ---- state ---------------------------------------------------------------------------------------------
  const bool state_ok = state.q.size() >= 7 && finite(state.q) && finite(state.v);
  if (!state_ok) f |= kStateInvalid;
  st_.tilt = 0.0;
  if (state_ok) {
    const Eigen::Quaterniond qb(state.q(6), state.q(3), state.q(4), state.q(5));  // Pinocchio (x, y, z, w)
    st_.tilt = std::acos(std::clamp(qb.normalized().toRotationMatrix()(2, 2), -1.0, 1.0));
    if (st_.tilt > s_.max_tilt) f |= kBaseTilt;
  }
  // ---- joints (measured) ---------------------------------------------------------------------------------
  bool near_limit = false;
  if (sensors_ok) {
    const Eigen::VectorXd& q = obs.joints.q;
    for (Eigen::Index j = 0; j < q.size(); ++j) {
      if (q(j) < q_min_(j) - s_.position_margin || q(j) > q_max_(j) + s_.position_margin) f |= kJointPosition;
      else if (q(j) < q_min_(j) || q(j) > q_max_(j)) near_limit = true;
      if (std::abs(obs.joints.dq(j)) > s_.velocity_factor * v_max_(j)) f |= kJointVelocity;
    }
  }
  // ---- controller ----------------------------------------------------------------------------------------
  st_.controller_failures = health.ok ? 0 : st_.controller_failures + 1;
  if (st_.controller_failures > s_.max_controller_failures) f |= kControllerFailure;
  st_.stale_policy = health.policy_stale ? st_.stale_policy + 1 : 0;
  if (st_.stale_policy > s_.max_stale_policy) f |= kPolicyStale;
  st_.viability_conflict = health.viability_conflicts > 0 ? st_.viability_conflict + 1 : 0;
  if (st_.viability_conflict > s_.max_viability_conflict) f |= kViabilityConflict;
  if (!finite(cmd.tau_ff) || !finite(cmd.q_des) || !finite(cmd.dq_des) || !finite(cmd.kp) || !finite(cmd.kd)) f |= kCommandInvalid;

  // ---- transitions ---------------------------------------------------------------------------------------
  // Emergency (Damping): invalid or stale sensors, invalid state, excessive tilt.
  const std::uint32_t emergency = f & (kSensorInvalid | kSensorStale | kStateInvalid | kBaseTilt);
  // Hold-type faults: joint hold from double support; from single support a joint hold is not assumed safe.
  const std::uint32_t hold = f & (kJointPosition | kJointVelocity | kControllerFailure | kPolicyStale | kCommandInvalid | kViabilityConflict);
  if (emergency) escalate(now, Mode::Damping, emergency, obs);
  if (hold) escalate(now, health.double_support && sensors_ok ? Mode::Fallback : Mode::Damping, hold, obs);
  if (st_.mode == Mode::Nominal || st_.mode == Mode::Degraded)
    st_.mode = (near_limit || health.policy_stale || !health.ok || health.viability_conflicts > 0) ? Mode::Degraded : Mode::Nominal;

  // ---- command -------------------------------------------------------------------------------------------
  const Eigen::Index nj = effort_.size();
  if (st_.mode == Mode::Damping) {
    cmd.tau_ff.setZero(nj);
    cmd.kp.setZero(nj);
    cmd.kd.setConstant(nj, s_.kd_damp);
    cmd.dq_des.setZero(nj);
    if (sensors_ok) cmd.q_des = obs.joints.q;
    else cmd.q_des.setZero(nj);
  } else if (st_.mode == Mode::Fallback) {
    cmd.tau_ff.setZero(nj);
    cmd.q_des = q_hold_;
    cmd.dq_des.setZero(nj);
    cmd.kp.setConstant(nj, s_.kp_hold);
    cmd.kd.setConstant(nj, s_.kd_hold);
  } else {
    // Feed-forward torque rate limit, then the total motor torque (tau_ff + PD on the measured state) within
    // the effort limit by adjusting tau_ff (the motor driver clamps too; here it is explicit and counted).
    if (have_last_) {
      const double max_step = s_.max_torque_rate * s_.period;
      for (Eigen::Index j = 0; j < nj; ++j) {
        const double d = cmd.tau_ff(j) - last_tau_ff_(j);
        if (std::abs(d) > max_step) {
          cmd.tau_ff(j) = last_tau_ff_(j) + std::copysign(max_step, d);
          f |= kTorqueRate;
        }
      }
    }
    if (sensors_ok)
      for (Eigen::Index j = 0; j < nj; ++j) {
        const double pd = cmd.kp(j) * (cmd.q_des(j) - obs.joints.q(j)) + cmd.kd(j) * (cmd.dq_des(j) - obs.joints.dq(j));
        const double total = cmd.tau_ff(j) + pd;
        if (std::abs(total) > effort_(j)) {
          cmd.tau_ff(j) = std::clamp(total, -effort_(j), effort_(j)) - pd;
          f |= kTorqueClamped;
        }
      }
    if (f & (kTorqueRate | kTorqueClamped)) {
      st_.mode = Mode::Degraded;
      ++st_.clamped_ticks;
    }
  }
  last_tau_ff_ = cmd.tau_ff;
  have_last_ = true;
  st_.faults = f;
  if (st_.mode == Mode::Degraded) ++st_.degraded_ticks;
  if (st_.mode == Mode::Fallback) ++st_.fallback_ticks;
  if (st_.mode == Mode::Damping) ++st_.damping_ticks;
}

}  // namespace hc::safety
