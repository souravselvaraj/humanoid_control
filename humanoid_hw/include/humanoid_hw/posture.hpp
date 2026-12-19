// Stages 2b and 3 of commissioning (docs/HARDWARE_COMMISSIONING.md, D-075): a joint-space hold at low gain, brought from the
// measured posture to a target posture along a smooth, bounded reference (PostureSession), or one joint at a time with every
// other joint damped (JointTestSession). Pure logic: no DDS, no clock, no robot model; no allocation per tick. Joint order: the model's. Units: rad,
// rad/s, N m, s.
//
// The command is a PD hold the motors evaluate themselves, tau = kp (q_ref - q) + kd (dq_ref - dq), no feedforward torque.
// This code predicts that torque from the newest measured state and supervises it; the motors compute it from theirs.
//
// PostureSession, per tick (every 2 ms):
//   phase   | what is commanded                                                | ends when
//   Ramp    | q_ref = the posture measured at the start, dq_ref = 0; kp from 0  | ramp_s elapsed
//           | to its value, kd from the damping gain to its value (no motion)   |
//   Move    | q_ref along a quintic from the start posture to the target, one   | the reference reaches the target
//           | duration for all joints (each joint within v_ref_max, a_ref_max); |
//           | its progress slowed smoothly (rate r in [0, 1], |dr/dt| <= 2/s)   |
//           | while a joint falls further behind: further than e_pause from its |
//           | reference AND its error growing faster than lag_speed (the speed  |
//           | difference along the error). A steady error, as gravity leaves    |
//           | under a PD hold (load / kp), does not stop the reference.         |
//   Hold    | q_ref = target                                                    | hold_s elapsed (Ended, time), or the caller ends
//   Damping | kp 0, dq_ref 0, kd the damping gain: after any fault              | abort_damping_s elapsed (Ended, aborted)
// Faults (any phase but Damping; checked every tick, in this order): no usable state, or the newest older than max_state_age;
// a motor fault code; a joint speed above v_abort; a joint further than e_abort from its reference; a predicted torque beyond
// tau_max of its joint; the commanded torque changing faster than tau_rate_max: this tick's command against the last tick's,
// both evaluated at THIS tick's measured state (what the program changes; the robot's motion and the sensors' noise cancel,
// which with 2 mrad of encoder noise would otherwise reach kp x 3 mrad per tick). Every fault: Damping, then the end. There is no
// way back from Damping, and nothing ever moves on to standing or walking: what follows is the caller's, after the operator.
#pragma once

#include "humanoid_common/types.hpp"

#include <Eigen/Core>

#include <cstdint>
#include <string>
#include <vector>

namespace hc::hw {

constexpr double kPostureKpCap = 150.0;  // [N m/rad] the largest hold gain this code accepts (the fallback's is 300)
constexpr double kPostureKdCap = 5.0;    // [N m s/rad]

struct PostureSettings {
  Eigen::VectorXd kp, kd;       // per joint: final gains, kp in [0, kPostureKpCap], kd in (0, kPostureKdCap]
  Eigen::VectorXd tau_max;      // per joint: bound of the predicted torque [N m], > 0
  Eigen::VectorXd target;       // per joint: the posture to reach [rad]
  double kd_damping = 1.0;      // the damping gain (start of the ramp; the fault reaction) [N m s/rad], (0, 3]
  double ramp_s = 2.0;          // gain ramp at the start posture
  double v_ref_max = 0.25;      // reference speed bound per joint [rad/s]
  double a_ref_max = 0.5;       // reference acceleration bound per joint [rad/s^2]
  double max_travel = 1.2;      // the largest |target - start| of any joint accepted at the start [rad]
  double e_pause = 0.05;        // reference slowed while a joint is further than this from it [rad] ...
  double lag_speed = 0.1;       // ... and its error grows faster than this [rad/s] (above the measured speed noise)
  double e_abort = 0.20;        // fault beyond this [rad]
  double v_abort = 1.5;         // fault: measured joint speed [rad/s]
  double tau_rate_max = 150.0;  // fault: change of the commanded torque at a fixed state [N m/s]
  double hold_s = 60.0;         // the hold ends after this (stage 3); the controller's supported start ends it itself
  double abort_damping_s = 2.0; // damping after a fault, then the end
  double max_state_age = 0.010; // [s]
  double settled_error = 0.08;  // "at the target": every joint within this of the target and slower than settled_speed (the
                                // PD hold's steady error under gravity is load / kp; the controller then needs 0.10)
  double settled_speed = 0.05;  // [rad/s], of the joint speeds low-passed over settled_filter_s (the measured speeds' noise,
  double settled_filter_s = 0.1; // 0.04 rad/s on the robot, D-071, would otherwise keep the largest of 23 joints above it)
};
// Checks the settings for n joints; throws std::invalid_argument with the reason.
void validatePostureSettings(const PostureSettings& s, int n);
// Reads [posture] of a configuration file: kp_<joint>, kd_<joint> and tau_max_<joint> for EVERY joint (no default gain), and the
// other bounds (optional keys of the same names as above, defaults otherwise). The target is the caller's: the deployment's
// standing posture. Validated.
PostureSettings loadPostureSettings(const std::string& path, const std::vector<std::string>& joints, const Eigen::VectorXd& target);

// The quintic from q0 to q1 over its duration (minimum jerk: zero speed and acceleration at both ends).
class PostureReference {
 public:
  PostureReference() = default;
  PostureReference(const Eigen::VectorXd& q0, const Eigen::VectorXd& q1, double v_max, double a_max);
  double duration() const { return duration_; }
  // At reference time tau in [0, duration]: position, and speed per unit of reference time.
  void at(double tau, Eigen::VectorXd& q, Eigen::VectorXd& dq) const;

 private:
  Eigen::VectorXd q0_, delta_;
  double duration_ = 0.0;
};

enum class PosturePhase { Ramp, Move, Hold, Damping, Ended };
const char* postureName(PosturePhase p);

class PostureSession {
 public:
  // start: the measured joint positions the hold begins from. Throws if a joint would have to travel beyond max_travel.
  PostureSession(PostureSettings s, const Eigen::VectorXd& start);
  // One tick at time t [s] (strictly increasing; the first call starts the ramp) with the newest usable state of this tick and
  // its age [s]; have_state false: none. Fills `cmd` (resized by the caller to n joints). motor_fault: the state reports one.
  void tick(double t, bool have_state, double state_age, bool motor_fault, const common::JointState& joints, common::MotorCommand& cmd);
  // Ends the session now, as the caller decides (a handover that is complete): Damping is not entered.
  void end(const char* why) { phase_ = PosturePhase::Ended, reason_ = why; }
  // The operator stops (Ctrl-C): Damping for abort_damping_s, then Ended; not counted as a fault.
  void stop(const char* why) {
    if (phase_ != PosturePhase::Damping && phase_ != PosturePhase::Ended) phase_ = PosturePhase::Damping, t_phase_ = t_prev_, reason_ = why;
  }
  PosturePhase phase() const { return phase_; }
  bool aborted() const { return aborted_; }
  const char* reason() const { return reason_; }
  // In Hold, every joint within settled_error of the target and slower than settled_speed, at the last tick.
  bool settled() const { return settled_; }
  const Eigen::VectorXd& reference() const { return q_ref_; }
  const Eigen::VectorXd& predictedTorque() const { return tau_; }
  double maxError() const { return max_error_; }  // largest |q - q_ref| at the last tick
  const PostureSettings& settings() const { return s_; }
  double moveDuration() const { return ref_.duration(); }

 private:
  void fault(const char* why);
  PostureSettings s_;
  PostureReference ref_;
  Eigen::VectorXd start_, q_ref_, dq_ref_, kp_, kd_, tau_, q_ref_prev_, dq_ref_prev_, kp_prev_, kd_prev_;
  Eigen::VectorXd e_, before_, dq_per_tau_;  // work vectors, sized once: tick() does not allocate (it runs in the control loop)
  Eigen::VectorXd dq_filtered_;              // the joint speeds, low-passed (settled)
  PosturePhase phase_ = PosturePhase::Ramp;
  double t0_ = -1.0, t_prev_ = 0.0, t_phase_ = 0.0, tau_ref_ = 0.0, rate_ = 0.0, max_error_ = 0.0;
  bool have_tau_ = false, aborted_ = false, settled_ = false;
  const char* reason_ = "";
};

// Stage 2b: one joint, every other one damped (kp 0, kd the damping gain). Tests on the chosen joint, in this order:
//   Pulse: tau_ff = +amplitude for pulse_s, then 0 for rest_s, then -amplitude for pulse_s, then 0 for rest_s; kp 0 and kd the
//          damping gain throughout. Fault: the joint moves more than max_motion from where it started.
//   Step:  a hold (kp, kd) at the start position for rest_s, then a step of +step to the reference for step_s, back for step_s.
//          Fault: |predicted torque| beyond tau_max, or the joint further than max_motion from the start.
// Every tick also: the state's age and motor faults as in PostureSession, every joint slower than v_abort, and every other joint
// within max_motion of where it started ("another joint reacting", stage 2b's abort). After the test, or on a fault: Damping for
// abort_damping_s, then Ended.
struct JointTestSettings {
  enum class Kind { Pulse, Step } kind = Kind::Pulse;
  int joint = -1;               // model index
  double amplitude = 0.5;       // Pulse [N m], (0, 3]
  double pulse_s = 0.2, rest_s = 1.0;
  double step = 0.05;           // Step [rad], (0, 0.1]
  double step_s = 1.0;
  double kp = 10.0, kd = 1.0;   // Step gains: kp (0, 20], kd (0, 3]
  double tau_max = 5.0;         // [N m]
  double max_motion = 0.3;      // [rad]
  double v_abort = 1.5;         // [rad/s], every joint
  double kd_damping = 1.0;      // every other joint, and the fault reaction
  double abort_damping_s = 2.0, max_state_age = 0.010;
};
void validateJointTestSettings(const JointTestSettings& s, int n);
// Reads [joint_test] (amplitude, pulse_s, rest_s, step, step_s, kp, kd, tau_max, max_motion, kd_damping, abort_damping_s); the
// joint by name. Validated.
JointTestSettings loadJointTestSettings(const std::string& path, const std::vector<std::string>& joints, const std::string& joint, JointTestSettings::Kind kind);

class JointTestSession {
 public:
  JointTestSession(JointTestSettings s, const Eigen::VectorXd& start);
  void tick(double t, bool have_state, double state_age, bool motor_fault, const common::JointState& joints, common::MotorCommand& cmd);
  PosturePhase phase() const { return phase_; }  // Move while testing, Damping, Ended
  void stop(const char* why) {  // the operator: Damping for abort_damping_s, then Ended; not a fault
    if (phase_ == PosturePhase::Move) phase_ = PosturePhase::Damping, reason_ = why;
  }
  bool aborted() const { return aborted_; }
  const char* reason() const { return reason_; }
  double commandedTorque() const { return tau_cmd_; }  // the tested joint's feedforward or predicted PD torque at the last tick

 private:
  void fault(const char* why);
  JointTestSettings s_;
  Eigen::VectorXd start_;
  PosturePhase phase_ = PosturePhase::Move;
  double t0_ = -1.0, t_damp_ = 0.0, tau_cmd_ = 0.0;
  bool aborted_ = false;
  const char* reason_ = "";
};

}  // namespace hc::hw
