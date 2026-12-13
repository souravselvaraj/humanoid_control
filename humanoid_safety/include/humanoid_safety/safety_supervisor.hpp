// Safety supervisor (PLAN §9; MATHEMATICS §13). The last stage before the motors: it checks the sensors,
// the state, the controller's health and the motor command itself, and passes, clamps or replaces the
// command. Independent of the MPC, the WBC solver and the GPU: it sees only common types and the robot's
// limits. Real-time safe (no allocation, no I/O) after construction.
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
  kSensorInvalid = 1u << 0,      // NaN/Inf in an observation, IMU quaternion not unit
  kSensorStale = 1u << 1,        // observation older than max_observation_age (watchdog)
  kStateInvalid = 1u << 2,       // NaN/Inf in the controller's state input
  kBaseTilt = 1u << 3,           // base tilt beyond max_tilt
  kJointPosition = 1u << 4,      // a joint beyond its position limit by more than position_margin
  kJointVelocity = 1u << 5,      // a joint beyond its velocity limit
  kTorqueClamped = 1u << 6,      // the total motor torque was clamped to the effort limit
  kTorqueRate = 1u << 7,         // the feed-forward torque rate was limited
  kControllerFailure = 1u << 8,  // the controller reported consecutive failures beyond max_controller_failures
  kPolicyStale = 1u << 9,        // the controller reported a stale policy
  kCommandInvalid = 1u << 10,    // NaN/Inf in the motor command
  kViabilityConflict = 1u << 11, // the WBC reported joints outside their viable set for longer than max_viability_conflict
};

struct SafetySettings {
  double period = 0.002;                 // command period [s]
  double max_tilt = 0.6;                 // base tilt (angle of the base z axis from vertical) [rad] -> Damping
  double position_margin = 0.05;         // beyond the URDF position limit [rad] -> Fallback/Damping
  double velocity_factor = 1.2;          // |dq| > factor * v_max -> Fallback/Damping
  double max_observation_age = 0.01;     // [s] watchdog -> Damping
  int max_controller_failures = 5;       // consecutive controller failures (10 ms; the controllers' torque-reuse
                                         // bound) -> Fallback/Damping
  int max_stale_policy = 50;             // consecutive stale-policy ticks (100 ms) -> Fallback/Damping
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
  bool policy_stale = false;             // the controller ran on a stale policy this tick
  bool double_support = true;            // both feet in the controller's contact set
  int viability_conflicts = 0;           // joints the WBC found outside their viable set this tick (Degraded while > 0)
};

struct SafetyStatus {
  Mode mode = Mode::Nominal;
  std::uint32_t faults = 0;              // this tick
  std::uint32_t latched = 0;             // the faults that caused the current Fallback/Damping
  long degraded_ticks = 0, fallback_ticks = 0, damping_ticks = 0, clamped_ticks = 0;
  int controller_failures = 0, stale_policy = 0, viability_conflict = 0;  // consecutive
  double tilt = 0.0;
  double transition_time = -1.0;         // time of the last mode escalation [s]
};

class SafetySupervisor {
 public:
  // effort, q_min, q_max, v_max: per actuated joint (model order).
  SafetySupervisor(const Eigen::VectorXd& effort, const Eigen::VectorXd& q_min, const Eigen::VectorXd& q_max,
                   const Eigen::VectorXd& v_max, SafetySettings settings = {});
  // Check this tick and make cmd safe in place. obs: the sensors as received; state: what the controller
  // used (q, v in Pinocchio conventions); now: the supervisor's clock [s].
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
};

}  // namespace hc::safety
