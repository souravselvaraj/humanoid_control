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
  double kd_damp = 5.0;                  // Damping [N m s/rad]
};

// What the supervisor needs to know from the controller this tick.
struct ControllerHealth {
  bool ok = true;                        // the controller produced a valid command this tick
  bool policy_stale = false;             // the controller ran on a stale policy this tick (outside a recovery)
  bool recovering = false;               // the controller is recovering from missing policies (Degraded; bounded)
  bool double_support = true;            // both feet in the controller's contact set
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
};

class SafetySupervisor {
 public:
  // effort, q_min, q_max, v_max: per actuated joint (model order).
  SafetySupervisor(const Eigen::VectorXd& effort, const Eigen::VectorXd& q_min, const Eigen::VectorXd& q_max,
                   const Eigen::VectorXd& v_max, SafetySettings settings = {});
  // Checkpoint 1: the observation as received (sizes, finite values, IMU quaternion, time stamp). 0 = valid.
  std::uint32_t checkObservation(double now, const common::RobotObservation& obs) const;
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
  Eigen::VectorXd q_hold_, last_tau_ff_;
  bool have_last_ = false;
  std::int64_t last_obs_t_ns_ = 0;  // previous tick's observation time stamp (out-of-order detection)
  bool have_obs_ = false;
};

}  // namespace hc::safety
