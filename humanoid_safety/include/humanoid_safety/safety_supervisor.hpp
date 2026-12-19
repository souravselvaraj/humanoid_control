// Safety supervisor (PLAN §9; MATHEMATICS §13). Three checkpoints per tick (review finding 3, D-040):
//   1. checkObservation(): before the estimator. An invalid observation is never passed to the estimator.
//   2. checkState(): before Pinocchio, the MPC and the WBC. An invalid state is never passed to a controller.
//   3. apply(): the last stage before the motors. It repeats 1 and 2 (the decision is the supervisor's, not
//      the caller's), checks the controller's health and the motor command itself, and passes, clamps or
//      replaces the command.
// Independent of the MPC, the WBC solver and the GPU: it sees only common types and the robot's limits.
// Real-time safe (no allocation, no I/O) after construction.
//
// Modes (monotone within an episode; leaving Fallback/Damping needs an explicit reset()):
//   Nominal   command passed through after the total-torque clamp and the torque-rate limit
//   Degraded  as Nominal, a non-critical check failed this tick (counted; e.g. a stale policy, a joint near
//             its position limit, a torque clamp)
//   Fallback  joint hold: tau = kp_hold (q_hold - q) - kd_hold dq around the posture at the transition
//             (only from double support: holding a single-support posture with a joint PD is not assumed
//             safe, PLAN §9 - from single support the supervisor goes to Damping)
//   Damping   tau = -kd_damp dq, kp = 0 (emergency; e.g. NaN in a sensor, base tilt beyond the limit)
// No fallback is assumed universally safe (PLAN §9): each transition is exercised by fault injection in the
// simulation tests; hardware validation is out of scope here (no actuation).
#pragma once

#include "humanoid_common/types.hpp"

#include <Eigen/Core>

#include <array>
#include <cstdint>
#include <limits>

namespace hc::safety {

enum class Mode { Nominal, Degraded, Fallback, Damping };
const char* toString(Mode m);

// Bit flags of the checks that failed (latest tick).
enum Fault : std::uint32_t {
  kSensorInvalid = 1u << 0,      // wrong joint-array sizes, NaN/Inf, IMU quaternion not unit
  kSensorStale = 1u << 1,        // observation older than max_observation_age (watchdog), from the future, or older
                                 // than the previous tick's (out of order)
  kStateInvalid = 1u << 2,       // the controller's state: not valid, wrong sizes, NaN/Inf, base quaternion not unit,
                                 // older than max_state_age or from the future
  kBaseTilt = 1u << 3,           // base tilt beyond max_tilt
  kJointPosition = 1u << 4,      // a joint beyond its position limit by more than position_margin
  kJointVelocity = 1u << 5,      // a joint beyond its velocity limit
  kTorqueClamped = 1u << 6,      // the total motor torque was clamped to the effort limit
  kTorqueRate = 1u << 7,         // the feed-forward torque rate was limited
  kControllerFailure = 1u << 8,  // the controller reported consecutive failures beyond max_controller_failures
  kPolicyStale = 1u << 9,        // the controller reported a stale policy
  kCommandInvalid = 1u << 10,    // wrong sizes, NaN/Inf, or PD gains outside [0, kp_max] x [0, kd_max] in the motor command
  kViabilityConflict = 1u << 11, // the WBC reported joints outside their viable set for longer than max_viability_conflict
  kRecoveryTimeout = 1u << 12,   // the controller's recovery from missing policies lasted longer than max_recovery
  kSensorBridged = 1u << 13,     // (D-050) no fresh valid packet this tick; the controller ran on the estimator's bounded
                                 // extrapolation (Degraded, not latched)
  kSensorLost = 1u << 14,        // (D-050) the observation link is lost: no fresh valid packet for max_observation_gap, or
                                 // more than max_bad_packets bad ones in the last packet_window ticks -> Fallback/Damping
  kJointRecovery = 1u << 15,     // (D-051) a joint beyond position_margin is in a certified, progressing, bounded recovery
                                 // (Degraded, not latched); kJointPosition once a condition fails
};

// Classification of the packet received in a tick (D-050).
enum class PacketClass { Fresh, Late, Corrupt, Repeated, OutOfOrder, Future };
const char* toString(PacketClass c);

struct ObservationVerdict {
  PacketClass packet = PacketClass::Fresh;
  bool use_for_estimator = false;  // valid content and newer than the last accepted packet (Fresh or Late)
  bool fresh = false;              // ... and at most max_observation_age old
  bool bridge = false;             // not fresh, within the bounds: the controller runs on the bounded extrapolation
  bool lost = false;               // not fresh, beyond the bounds (or bridging disabled)
  double gap = 0.0;                // [s] now - the newest accepted measurement
  int bad_in_window = 0;           // non-fresh ticks among the last packet_window
};

struct SafetySettings {
  double period = 0.002;                 // command period [s]
  double max_tilt = 0.6;                 // base tilt (angle of the base z axis from vertical) [rad] -> Damping
  double position_margin = 0.05;         // beyond the URDF position limit [rad] -> Fallback/Damping
  double velocity_factor = 1.2;          // |dq| > factor * v_max -> Fallback/Damping
  double max_observation_age = 0.01;     // [s] watchdog -> Damping
  double max_state_age = 0.01;           // [s] state time stamp (the estimator: its last accepted observation) -> Damping
  double imu_quat_tol = 1e-3;            // | |q_imu| - 1 | (the sensor's own normalization)
  double state_quat_tol = 1e-6;          // | |q_base| - 1 | (Pinocchio needs a unit quaternion)
  double kp_max = 500.0, kd_max = 20.0;  // motor-command gain bounds [N m/rad, N m s/rad]. Software sanity bounds, NOT
                                         // hardware values: above every gain this code commands (hold 300 / 5)
  int max_controller_failures = 5;       // consecutive controller failures (10 ms; the controllers' torque-reuse
                                         // bound) -> Fallback/Damping
  int max_stale_policy = 50;             // consecutive stale-policy ticks (100 ms) -> Fallback/Damping
  double max_recovery = 2.5;             // [s] longest controller recovery from missing policies -> Fallback/Damping
                                         // (D-041): finish the step in progress (t_swing + max_late = 0.8 s), then come to
                                         // rest (t_double 0.6 s + 3 LIP time constants 0.8 s) = 2.2 s, plus margin
  int max_viability_conflict = 25;       // consecutive ticks with a WBC viability conflict -> Fallback/Damping. The WBC
                                         // brakes such a joint (MATHEMATICS §11); 25 ticks = its viability horizon
                                         // (0.05 s), within which braking that works has restored viability.
  double max_torque_rate = 5.0e4;        // |d tau_ff / dt| [N m/s] (rate-limited, Degraded). Not a hardware value:
                                         // 2x the largest measured in nominal MPC walking (2.5e4, touchdowns; D-035)
  double kp_hold = 300.0, kd_hold = 5.0; // Fallback joint hold (the WBC demos' fallback gains)
  // D-075 (evaluation; off in every deployment): the hold keeps the controller's last feedforward torque, frozen at the
  // transition, instead of dropping it to zero. Without it the joints that carry the weight lose their gravity torque in one
  // tick and sag until kp_hold times the error replaces it (a step of the feedforward's size at the switch).
  bool hold_feedforward = false;
  double kd_damp = 5.0;                  // Damping [N m s/rad]
  // Observation faults (D-050; owner decision 2026-12-13). true: an invalid (corrupt), missing (repeated), out-of-order or
  // late packet is bridged - Degraded, the controller runs on the estimator's bounded extrapolation from the last valid
  // measurement - while the newest accepted measurement is at most max_observation_gap old and at most max_bad_packets
  // of the last packet_window ticks were bad; beyond either the link is lost (kSensorLost: Fallback from double support,
  // otherwise Damping). Base tilt, an invalid state and the other emergencies stay immediate. false (default): the
  // pre-D-050 behaviour, any invalid or stale packet is an emergency (Damping). The bounds are simulation candidates
  // (the 10 ms watchdog), NOT validated hardware values; the simulation configuration enables bridging.
  bool bridge_observation_faults = false;
  double max_observation_gap = 0.01;     // [s]
  int packet_window = 250;               // ticks (0.5 s at 500 Hz)
  int max_bad_packets = 50;              // 20 % of the window: repeated or intermittent corruption = an unreliable link
  // Joint-limit recovery (D-051; owner decision 2026-12-13). true: a joint beyond its limit by more than position_margin
  // (e.g. driven by an external force) does not escalate at once. It is a recoverable violation (Degraded,
  // kJointRecovery) while ALL hold: every command of the episode is certified by the controller (health.ok: the WBC's
  // solution passed its own residual checks, including the braking bound on that joint); after joint_recovery_brake_time
  // the deepest joint no longer moves deeper; the episode is at most joint_recovery_time old. Otherwise kJointPosition
  // (hold-type: Fallback from double support, otherwise Damping), as before. Joint velocity beyond its limit, tilt and the
  // other faults are unchanged. The violation depth itself is not a criterion: beyond the URDF range the plant's joint
  // presses on a stop (MuJoCo: a soft constraint) whose position on the G1 is unknown. false (default): the pre-D-051
  // behaviour. Simulation candidates, not hardware values.
  bool joint_limit_recovery = false;
  double joint_recovery_time = 0.5;        // [s]
  double joint_recovery_brake_time = 0.1;  // [s]
  // Severity ceiling [rad] beyond the URDF range: deeper is severe at once (kJointPosition). +inf (default): no depth
  // bound. The simulation value is a candidate tied to MuJoCo's soft range limits (every survived foot lift stayed within
  // 0.12 rad), NOT the G1's stop position, which is unknown.
  double joint_recovery_max_depth = std::numeric_limits<double>::infinity();
  // Load-bearing support for the joint hold (D-052): a hold-type fault gives Fallback only if both feet are in the contact
  // set AND the smaller one carries at least this share of the commanded vertical load; otherwise Damping. 0 = the
  // nominal contact set alone (pre-D-052). With no force sensors the share is inferred from the WBC's certified contact
  // forces; a simulation candidate.
  double min_support_fraction = 0.0;
  // Capturable joint hold (D-052): Fallback also needs the DCM at least this far inside the two-foot support polygon
  // [m]; +inf disables the check (pre-D-052). A joint hold freezes the posture: outside, it cannot stand.
  double min_hold_dcm_inside = std::numeric_limits<double>::infinity();
};

// What the supervisor needs to know from the controller this tick.
struct ControllerHealth {
  bool ok = true;                        // the controller produced a valid command this tick
  bool policy_stale = false;             // the controller ran on a stale policy this tick (outside a recovery)
  bool recovering = false;               // the controller is recovering from missing policies (Degraded; bounded)
  bool double_support = true;            // both feet in the controller's contact set AND, where the caller can tell, both
                                         // load-bearing (D-052: see support_fraction)
  double support_fraction = 0.5;         // smaller foot's share of the commanded vertical load (no force sensors: the
                                         // WBC's last certified contact forces; 0.5 = equal; the caller's best inference)
  double hold_dcm_margin = -1e9;         // signed distance of the DCM from the two-foot support polygon [m] (negative
                                         // inside); -1e9: unknown (the caller cannot tell; treated as inside)
  int viability_conflicts = 0;           // joints the WBC found outside their viable set this tick (Degraded while > 0)
};

struct SafetyStatus {
  Mode mode = Mode::Nominal;
  std::uint32_t faults = 0;              // this tick
  std::uint32_t latched = 0;             // the faults that caused the current Fallback/Damping
  long degraded_ticks = 0, fallback_ticks = 0, damping_ticks = 0, clamped_ticks = 0;
  int controller_failures = 0, stale_policy = 0, viability_conflict = 0, recovery = 0;  // consecutive
  double tilt = 0.0;
  double transition_time = -1.0;         // time of the last mode escalation [s]
  // Joint-limit recovery (D-051).
  long joint_recoveries = 0, joint_recovery_ticks = 0;
  double longest_joint_recovery = 0.0;   // [s]
  // Observation link (D-050).
  long packets_corrupt = 0, packets_repeated = 0, packets_out_of_order = 0, packets_late = 0, packets_future = 0;
  long bridged_ticks = 0;
  double max_bridged_gap = 0.0;          // [s] longest gap bridged
};

class SafetySupervisor {
 public:
  // effort, q_min, q_max, v_max: per actuated joint (model order).
  SafetySupervisor(const Eigen::VectorXd& effort, const Eigen::VectorXd& q_min, const Eigen::VectorXd& q_max,
                   const Eigen::VectorXd& v_max, SafetySettings settings = {});
  // Checkpoint 1: the observation as received (sizes, finite values, IMU quaternion, time stamp). 0 = valid.
  std::uint32_t checkObservation(double now, const common::RobotObservation& obs) const;
  // Checkpoint 1 with the link state (D-050): classify this tick's packet against the last accepted one and update the
  // bad-packet history. Call once per tick, before the estimator; apply() of the same tick uses this verdict when
  // bridge_observation_faults is on. Real-time safe.
  const ObservationVerdict& assessObservation(double now, const common::RobotObservation& obs);
  const ObservationVerdict& verdict() const { return verdict_; }
  // Checkpoint 2: the state a controller would use (valid flag, sizes, finite values, unit base quaternion,
  // time stamp). 0 = valid.
  std::uint32_t checkState(double now, const common::RobotState& state) const;
  // Checkpoint 3: check this tick and make cmd safe in place. obs: the sensors as received; state: what the
  // controller used (q, v in Pinocchio conventions); now: the supervisor's clock [s]. If checkpoint 1 or 2
  // failed, the caller must not have run the estimator / controller on them; cmd is replaced (Damping).
  void apply(double now, const common::RobotObservation& obs, const common::RobotState& state, const ControllerHealth& health,
             common::MotorCommand& cmd);
  void reset();  // back to Nominal (operator action)
  const SafetyStatus& status() const { return st_; }
  const SafetySettings& settings() const { return s_; }

 private:
  void escalate(double now, Mode m, std::uint32_t cause, const common::RobotObservation& obs);
  Eigen::VectorXd effort_, q_min_, q_max_, v_max_;
  SafetySettings s_;
  SafetyStatus st_;
  Eigen::VectorXd q_hold_, last_tau_ff_, hold_ff_;
  bool have_last_ = false;
  std::int64_t last_obs_t_ns_ = 0;  // previous tick's observation time stamp (out-of-order detection)
  bool have_obs_ = false;
  double jr_since_ = -1.0;               // joint-limit recovery episode start [s] (< 0: none; D-051)
  bool jr_certified_ = true;             // every command of the episode certified
  // Link state (D-050).
  ObservationVerdict verdict_;
  bool verdict_this_tick_ = false;
  std::int64_t accepted_t_ns_ = 0;  // newest packet with valid content (Fresh or Late)
  bool have_accepted_ = false;
  std::array<bool, 1024> bad_ring_{};
  int bad_head_ = 0, bad_count_ = 0;
  Eigen::VectorXd last_valid_q_;    // joints of the newest valid packet (Fallback hold posture when the current one is corrupt)
};

}  // namespace hc::safety
