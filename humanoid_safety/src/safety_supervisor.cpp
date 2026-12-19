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

std::uint32_t SafetySupervisor::checkObservation(double now, const common::RobotObservation& obs) const {
  const Eigen::Index nj = effort_.size();
  std::uint32_t f = 0;
  const bool sizes = obs.joints.q.size() == nj && obs.joints.dq.size() == nj;
  if (!sizes || !finite(obs.joints.q) || !finite(obs.joints.dq) || !obs.imu.quat_wxyz.allFinite() || !obs.imu.gyro.allFinite() ||
      !obs.imu.accel.allFinite() || !(std::abs(obs.imu.quat_wxyz.norm() - 1.0) <= s_.imu_quat_tol))
    f |= kSensorInvalid;
  const double age = now - 1e-9 * static_cast<double>(obs.t_ns);
  // Stale (watchdog), from the future (clock error), or older than the previous tick's (out of order).
  if (!(age <= s_.max_observation_age) || age < -1e-6 || (have_obs_ && obs.t_ns < last_obs_t_ns_)) f |= kSensorStale;
  return f;
}

const char* toString(PacketClass c) {
  switch (c) {
    case PacketClass::Fresh: return "fresh";
    case PacketClass::Late: return "late";
    case PacketClass::Corrupt: return "corrupt";
    case PacketClass::Repeated: return "repeated";
    case PacketClass::OutOfOrder: return "out of order";
    case PacketClass::Future: return "future";
  }
  return "?";
}

const ObservationVerdict& SafetySupervisor::assessObservation(double now, const common::RobotObservation& obs) {
  ObservationVerdict& v = verdict_;
  const bool content_ok = (checkObservation(now, obs) & kSensorInvalid) == 0;
  const double age = now - 1e-9 * static_cast<double>(obs.t_ns);
  if (!content_ok) v.packet = PacketClass::Corrupt;
  else if (age < -1e-6) v.packet = PacketClass::Future;  // clock error: never used
  else if (have_accepted_ && obs.t_ns == accepted_t_ns_) v.packet = PacketClass::Repeated;
  else if (have_accepted_ && obs.t_ns < accepted_t_ns_) v.packet = PacketClass::OutOfOrder;
  else v.packet = age <= s_.max_observation_age ? PacketClass::Fresh : PacketClass::Late;
  v.use_for_estimator = v.packet == PacketClass::Fresh || v.packet == PacketClass::Late;
  v.fresh = v.packet == PacketClass::Fresh;
  if (v.use_for_estimator) {
    accepted_t_ns_ = obs.t_ns;
    have_accepted_ = true;
    last_valid_q_ = obs.joints.q;  // sized at the first packet; equal sizes afterwards (no allocation)
  }
  switch (v.packet) {
    case PacketClass::Corrupt: ++st_.packets_corrupt; break;
    case PacketClass::Repeated: ++st_.packets_repeated; break;
    case PacketClass::OutOfOrder: ++st_.packets_out_of_order; break;
    case PacketClass::Late: ++st_.packets_late; break;
    case PacketClass::Future: ++st_.packets_future; break;
    case PacketClass::Fresh: break;
  }
  // Sliding window of bad (non-fresh) ticks.
  const int W = std::clamp(s_.packet_window, 1, static_cast<int>(bad_ring_.size()));
  const bool bad = !v.fresh;
  if (bad_ring_[static_cast<std::size_t>(bad_head_)]) --bad_count_;
  bad_ring_[static_cast<std::size_t>(bad_head_)] = bad;
  if (bad) ++bad_count_;
  bad_head_ = (bad_head_ + 1) % W;
  v.bad_in_window = bad_count_;
  v.gap = have_accepted_ ? now - 1e-9 * static_cast<double>(accepted_t_ns_) : 1e9;
  if (v.fresh) {
    v.bridge = v.lost = false;
  } else {
    v.lost = !s_.bridge_observation_faults || !(v.gap <= s_.max_observation_gap + 1e-9) || v.bad_in_window > s_.max_bad_packets;
    v.bridge = !v.lost;
  }
  // A fresh packet also needs the window within bounds (intermittent corruption: the link is unreliable).
  if (v.fresh && s_.bridge_observation_faults && v.bad_in_window > s_.max_bad_packets) v.lost = true;
  verdict_this_tick_ = true;
  return v;
}

std::uint32_t SafetySupervisor::checkState(double now, const common::RobotState& state) const {
  const Eigen::Index nj = effort_.size();
  if (!state.valid || state.q.size() != 7 + nj || state.v.size() != 6 + nj || !finite(state.q) || !finite(state.v)) return kStateInvalid;
  if (!(std::abs(state.q.segment<4>(3).norm() - 1.0) <= s_.state_quat_tol)) return kStateInvalid;
  const double age = now - 1e-9 * static_cast<double>(state.t_ns);
  if (!(age <= s_.max_state_age) || age < -1e-6) return kStateInvalid;
  // The newest measurement in it (D-050: an extrapolated state refers to now but carries older data).
  const double mage = now - 1e-9 * static_cast<double>(common::measurementTime(state));
  if (!(mage <= std::max(s_.max_state_age, s_.bridge_observation_faults ? s_.max_observation_gap : 0.0) + 1e-9)) return kStateInvalid;
  return 0;
}

SafetySupervisor::SafetySupervisor(const Eigen::VectorXd& effort, const Eigen::VectorXd& q_min, const Eigen::VectorXd& q_max,
                                   const Eigen::VectorXd& v_max, SafetySettings settings)
    : effort_(effort), q_min_(q_min), q_max_(q_max), v_max_(v_max), s_(settings) {
  q_hold_.setZero(effort_.size());
  last_tau_ff_.setZero(effort_.size());
  hold_ff_.setZero(effort_.size());  // sized here: the transition must not allocate
}

void SafetySupervisor::reset() {
  st_ = SafetyStatus{};
  have_last_ = false;
  have_obs_ = false;
  last_obs_t_ns_ = 0;
  verdict_ = ObservationVerdict{};
  verdict_this_tick_ = false;
  accepted_t_ns_ = 0;
  have_accepted_ = false;
  bad_ring_.fill(false);
  bad_head_ = bad_count_ = 0;
  jr_since_ = -1.0;
  jr_certified_ = true;
}

void SafetySupervisor::escalate(double now, Mode m, std::uint32_t cause, const common::RobotObservation& obs) {
  if (static_cast<int>(m) <= static_cast<int>(st_.mode)) {
    st_.latched |= cause;
    return;
  }
  if (m == Mode::Fallback) {  // hold the posture at the transition (the newest valid joints if this packet is not valid)
    const bool valid = obs.joints.q.size() == q_hold_.size() && obs.joints.q.allFinite();
    q_hold_ = valid ? obs.joints.q : (last_valid_q_.size() == q_hold_.size() ? last_valid_q_ : q_hold_);
    hold_ff_ = last_tau_ff_;  // the last feedforward sent (rate-limited, nominal or degraded); used only with hold_feedforward
  }
  st_.mode = m;
  st_.latched |= cause;
  st_.transition_time = now;
}

void SafetySupervisor::apply(double now, const common::RobotObservation& obs, const common::RobotState& state,
                             const ControllerHealth& health, common::MotorCommand& cmd) {
  // ---- checkpoints 1 and 2 (repeated: the verdict is the supervisor's) --------------------------------------
  const bool bridging = s_.bridge_observation_faults && verdict_this_tick_;
  verdict_this_tick_ = false;
  std::uint32_t f = 0;
  bool sensors_ok = false;
  if (bridging) {
    // D-050: this tick's verdict. A non-fresh packet is Degraded while bridged and a hold-type fault once the link is lost.
    sensors_ok = verdict_.use_for_estimator;
    if (!verdict_.fresh) f |= verdict_.lost ? kSensorLost : kSensorBridged;
    if (verdict_.fresh && verdict_.lost) f |= kSensorLost;  // intermittent corruption beyond the window bound
    if (verdict_.bridge) {
      ++st_.bridged_ticks;
      st_.max_bridged_gap = std::max(st_.max_bridged_gap, verdict_.gap);
    }
  } else {
    f = checkObservation(now, obs);
    sensors_ok = (f & kSensorInvalid) == 0;
  }
  const std::uint32_t state_fault = checkState(now, state);
  // A lost link (D-050) leaves no current state by construction: its response (kSensorLost: Fallback from double
  // support, otherwise Damping) decides, not the state's emergency. With a live link an invalid state stays an emergency.
  // In Fallback (D-050, bridging on) the joint hold does not use the state: an invalid state there (e.g. the estimator
  // invalid after an outage) does not escalate to Damping; the tilt check (needs a valid state) stays.
  f |= ((bridging && verdict_.lost) || (s_.bridge_observation_faults && st_.mode == Mode::Fallback)) ? 0u : state_fault;
  const bool state_ok = state_fault == 0;
  last_obs_t_ns_ = sensors_ok ? obs.t_ns : last_obs_t_ns_;
  have_obs_ = have_obs_ || sensors_ok;
  st_.tilt = 0.0;
  if (state_ok) {
    const Eigen::Quaterniond qb(state.q(6), state.q(3), state.q(4), state.q(5));  // Pinocchio (x, y, z, w)
    st_.tilt = std::acos(std::clamp(qb.normalized().toRotationMatrix()(2, 2), -1.0, 1.0));
    if (st_.tilt > s_.max_tilt) f |= kBaseTilt;
  } else if (s_.bridge_observation_faults && sensors_ok) {
    // No usable state (e.g. the estimator invalid after an outage, in Fallback): the tilt from this valid packet's IMU
    // quaternion (w, x, y, z), so the joint hold keeps its tilt supervision (D-050). The G1 rev_1_0 pelvis IMU has no
    // mounting rotation (URDF; D-034): its frame's tilt is the pelvis tilt, up to the IMU's own orientation error.
    const Eigen::Quaterniond qi(obs.imu.quat_wxyz(0), obs.imu.quat_wxyz(1), obs.imu.quat_wxyz(2), obs.imu.quat_wxyz(3));
    st_.tilt = std::acos(std::clamp(qi.normalized().toRotationMatrix()(2, 2), -1.0, 1.0));
    if (st_.tilt > s_.max_tilt) f |= kBaseTilt;
  }
  // ---- joints (measured) ---------------------------------------------------------------------------------
  bool near_limit = false;
  bool beyond_margin = false;
  double deepest = 0.0, deepest_vel = 0.0;  // the deepest violation beyond the margin and its velocity toward the limit
  if (sensors_ok) {
    const Eigen::VectorXd& q = obs.joints.q;
    for (Eigen::Index j = 0; j < q.size(); ++j) {
      const double over_hi = q(j) - q_max_(j), over_lo = q_min_(j) - q(j);
      if (over_hi > s_.position_margin || over_lo > s_.position_margin) {
        beyond_margin = true;
        const double depth = std::max(over_hi, over_lo);
        if (depth > deepest) {
          deepest = depth;
          deepest_vel = over_hi > over_lo ? obs.joints.dq(j) : -obs.joints.dq(j);
        }
      } else if (over_hi > 0.0 || over_lo > 0.0) {
        near_limit = true;
      }
      if (std::abs(obs.joints.dq(j)) > s_.velocity_factor * v_max_(j)) f |= kJointVelocity;
    }
  }
  if (beyond_margin) {
    if (!s_.joint_limit_recovery) {
      f |= kJointPosition;
    } else {
      // D-051: a recoverable violation while certified, progressing and within its deadline.
      if (jr_since_ < 0.0) {
        jr_since_ = now;
        jr_certified_ = true;
        ++st_.joint_recoveries;
      }
      jr_certified_ = jr_certified_ && health.ok;
      const double age = now - jr_since_;
      const bool progressing = age < s_.joint_recovery_brake_time || deepest_vel <= 0.0;
      const bool shallow = deepest <= s_.joint_recovery_max_depth;  // severity ceiling (simulation candidate)
      if (jr_certified_ && progressing && shallow && age <= s_.joint_recovery_time + 1e-9) {
        f |= kJointRecovery;
        ++st_.joint_recovery_ticks;
        st_.longest_joint_recovery = std::max(st_.longest_joint_recovery, age);
      } else {
        f |= kJointPosition;
      }
    }
  } else {
    jr_since_ = -1.0;
  }
  // ---- controller ----------------------------------------------------------------------------------------
  st_.controller_failures = health.ok ? 0 : st_.controller_failures + 1;
  if (st_.controller_failures > s_.max_controller_failures) f |= kControllerFailure;
  st_.stale_policy = health.policy_stale ? st_.stale_policy + 1 : 0;
  if (st_.stale_policy > s_.max_stale_policy) f |= kPolicyStale;
  st_.recovery = health.recovering ? st_.recovery + 1 : 0;
  if (st_.recovery * s_.period > s_.max_recovery + 1e-9) f |= kRecoveryTimeout;
  st_.viability_conflict = health.viability_conflicts > 0 ? st_.viability_conflict + 1 : 0;
  if (st_.viability_conflict > s_.max_viability_conflict) f |= kViabilityConflict;
  {
    const Eigen::Index nj = effort_.size();
    const bool sizes = cmd.tau_ff.size() == nj && cmd.q_des.size() == nj && cmd.dq_des.size() == nj && cmd.kp.size() == nj &&
                       cmd.kd.size() == nj;
    // Gains: finite and within [0, max] (NaN fails every comparison).
    const bool gains = sizes && (cmd.kp.array() >= 0.0).all() && (cmd.kp.array() <= s_.kp_max).all() && (cmd.kd.array() >= 0.0).all() &&
                       (cmd.kd.array() <= s_.kd_max).all();
    if (!sizes || !gains || !finite(cmd.tau_ff) || !finite(cmd.q_des) || !finite(cmd.dq_des)) f |= kCommandInvalid;
  }

  // ---- transitions ---------------------------------------------------------------------------------------
  // Emergency (Damping): invalid or stale sensors, invalid state, excessive tilt.
  const std::uint32_t emergency = f & (kSensorInvalid | kSensorStale | kStateInvalid | kBaseTilt);
  // Hold-type faults: joint hold from double support; from single support a joint hold is not assumed safe.
  const std::uint32_t hold = f & (kJointPosition | kJointVelocity | kControllerFailure | kPolicyStale | kCommandInvalid | kViabilityConflict |
                                  kRecoveryTimeout | kSensorLost);
  if (emergency) escalate(now, Mode::Damping, emergency, obs);
  // A joint hold needs a hold posture: this packet's joints, or with bridging (D-050) the newest valid ones.
  const bool hold_posture = sensors_ok || (bridging && last_valid_q_.size() == q_hold_.size());
  // In Fallback (D-050, bridging on) a further hold-type fault does not escalate to Damping: the joint hold is already the
  // response, and the controller's contact set (it may resume after an outage with its planner advanced) no longer
  // describes the held robot. Emergencies (tilt) still escalate.
  // Load-bearing double support (D-052): the nominal contact set alone is not enough for a stable joint hold (an
  // unloading foot is in the set until its lift-off).
  const bool capturable = !std::isfinite(s_.min_hold_dcm_inside) || health.hold_dcm_margin <= -s_.min_hold_dcm_inside;
  const bool supported = health.double_support && health.support_fraction >= s_.min_support_fraction && capturable;
  // In Fallback (bridging on) the controller-derived hold faults (its stale contact set, failures, stale policy,
  // recovery, viability, joint position, link loss) stay latched in the hold; a joint moving beyond its velocity limit
  // under the hold means the hold itself is failing: Damping.
  if (hold && s_.bridge_observation_faults && st_.mode == Mode::Fallback) {
    if (hold & kJointVelocity) escalate(now, Mode::Damping, hold, obs);
    else st_.latched |= hold;
  } else if (hold) {
    escalate(now, supported && hold_posture ? Mode::Fallback : Mode::Damping, hold, obs);
  }
  if (st_.mode == Mode::Nominal || st_.mode == Mode::Degraded)
    st_.mode = (near_limit || health.policy_stale || health.recovering || !health.ok || health.viability_conflicts > 0 ||
                (f & (kSensorBridged | kJointRecovery))) ? Mode::Degraded
                                                                                                                         : Mode::Nominal;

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
    if (s_.hold_feedforward && hold_ff_.size() == nj) cmd.tau_ff = hold_ff_;
    else cmd.tau_ff.setZero(nj);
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
    // The joint state for the PD part: this packet's, or on a bridged tick with an invalid packet (D-050) the state the
    // controller used (the estimator's extrapolation), so the total-torque limit is applied on every commanded tick.
    const bool joints_from_state = !sensors_ok && state_ok && s_.bridge_observation_faults;
    if (sensors_ok || joints_from_state)
      for (Eigen::Index j = 0; j < nj; ++j) {
        const double qj = sensors_ok ? obs.joints.q(j) : state.q(7 + j), vj = sensors_ok ? obs.joints.dq(j) : state.v(6 + j);
        const double pd = cmd.kp(j) * (cmd.q_des(j) - qj) + cmd.kd(j) * (cmd.dq_des(j) - vj);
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
