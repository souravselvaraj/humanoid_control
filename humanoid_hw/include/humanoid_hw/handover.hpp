// The supported start (D-075): from the posture stage (posture.hpp) to the locomotion controller, in ONE process with ONE command
// writer, so that no other writer ever exists and the motors never go without commands. Pure logic: no DDS, no clock, no model.
//
// The operator takes three steps, each typed: START (the posture stage begins: the robot in its support, feet free), GROUND (the
// support lowered until the feet stand on the floor; the controller and its estimator are initialized from the measured state
// now and run in the shadow: computed, not sent), HANDOVER (when READY is shown: the commands pass from the posture stage to the
// controller). The controller then only stands; nothing here walks.
//
//   phase      | command sent                                   | next
//   Posture    | the posture stage's                            | GROUND typed while the posture is settled: Shadow
//   Shadow     | the posture stage's; the controller computes   | every readiness condition held for shadow_s: Ready
//   Ready      | the posture stage's                            | HANDOVER typed, all still holding: Blend; a condition lost: Shadow
//   Blend      | blendCommands(posture, controller, w(t)),      | w reaches 1: Controller; the controller or its estimator not
//              | w = smoothstep of (t - t0) / blend_s           | ready: Reverting
//   Reverting  | the blend, w falling linearly to 0 in revert_s | w = 0: Shadow (HANDOVER must be typed again)
//   Controller | the controller's (its supervisor and the       | (the caller's; the posture stage has ended)
//              | certifier decide every fault from here)        |
//   Damping    | damping                                        | the posture stage ended: Ended
// A fault of the posture stage (any phase before Controller) is Damping: the posture stage's own reaction (posture.hpp).
// Readiness (all of them, every tick): the posture settled; this controller's start conditions (standing posture within 0.10 rad,
// upright, still, soles level); the estimator agrees with the IMU and the kinematics (the caller's test); the controller healthy
// (WBC solved, an MPC policy covering now, the supervisor nominal); the feet loaded: they carry 50 to 90 % of the weight, as
// estimated from the knees' torques (D-075: with more on the support the controller's plans are rejected, with less the posture
// stage cannot balance the robot).
#pragma once

namespace hc::hw {

enum class HandoverPhase { Posture, Shadow, Ready, Blend, Reverting, Controller, Damping, Ended };
const char* handoverName(HandoverPhase p);

struct HandoverSettings {
  double shadow_s = 2.0;  // readiness held this long in the shadow before READY
  double blend_s = 1.0;   // posture to controller
  double revert_s = 0.2;  // back to the posture stage, from wherever the blend was
};

struct HandoverInputs {
  bool posture_settled = false;  // PostureSession::settled()
  bool posture_fault = false;    // the posture stage is in Damping or ended by a fault
  bool posture_ended = false;    // the posture stage has ended (after its damping)
  bool start_ok = false;         // the controller's start conditions
  bool estimator_ok = false;
  bool controller_ok = false;
  bool feet_loaded = false;      // the feet carry the share of the weight the controller can take over with (the caller's estimate)
  bool ground = false;           // the operator typed GROUND
  bool handover = false;         // the operator typed HANDOVER (true for one tick: the caller clears it)
};

class HandoverSession {
 public:
  explicit HandoverSession(HandoverSettings s = {});
  // One tick at time t [s]; returns the controller's share w in [0, 1] of the command to send (Posture, Shadow, Ready: 0;
  // Controller: 1; Damping, Ended: 0 - the caller sends the posture stage's damping).
  double tick(double t, const HandoverInputs& in);
  HandoverPhase phase() const { return phase_; }
  // True for the one tick at which GROUND was accepted: the caller initializes the controller and the estimator now.
  bool initializeNow() const { return initialize_now_; }
  bool ready() const { return phase_ == HandoverPhase::Ready; }
  const char* reason() const { return reason_; }  // why the last revert, or which readiness condition is missing
  int reverts() const { return reverts_; }

 private:
  HandoverSettings s_;
  HandoverPhase phase_ = HandoverPhase::Posture;
  double t_ok_ = -1.0, t_phase_ = 0.0, w_ = 0.0, w_from_ = 0.0;
  bool initialize_now_ = false;
  int reverts_ = 0;
  const char* reason_ = "";
};

}  // namespace hc::hw
