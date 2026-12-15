// Contact schedule, footholds, swing trajectories and CoM/heading references for two feet: the G1
// baseline (the MPC and WBC interfaces themselves take any number of contacts; this planner is the
// two-foot gait generator). Robot-independent: it is given foot poses and the CoM, never a model.
//
// Gait clock. The schedule is a function of a gait time tau = t - offset:
//   tau < t_start                       double support (initial)
//   step s = 0, 1, 2, ...  lift-off at   tau_s = t_start + s (t_swing + t_double)
//                          touchdown at  tau_s + t_swing, then double support for t_double
//   the left foot swings on even steps, the right foot on odd steps.
// Touchdown is an EVENT (kinematic detection by the controller; the G1 has no foot force sensors):
//   early touchdown (swing phase >= touchdown_window): the clock jumps to the end of the swing;
//   late touchdown: the clock is held just before the end of the swing (the foot keeps descending) for at
//   most max_late seconds; then the planner reports `late_touchdown_timeout` and stops stepping (the
//   controller decides what to do; nothing is silently assumed).
// The foothold of a landed foot is the measured pose (flattened, at ground height); the swing target of
// the next steps is planned from the commanded velocity (Walk) or the current foothold (StepInPlace).
//
// Thread use: update() is called by ONE thread (the control loop); sample() is const and allocation
// free, so it may be called for many times (the MPC horizon) between updates. Concurrent update() and
// sample() need external synchronization (M8 hands the planner state through a triple buffer).
#pragma once

#include <pinocchio/spatial/se3.hpp>

#include <Eigen/Core>

#include <array>

namespace hc::planning {

enum class GaitMode { Stand, StepInPlace, Walk };

struct GaitSettings {
  double t_start = 1.0;            // double support before the first lift-off [s]
  double t_swing = 0.5;            // single-support duration [s]
  double t_double = 0.6;           // double-support duration between steps [s]
  double step_height = 0.05;       // swing apex above the straight line lift-off -> foothold [m]
  double touchdown_depth = 0.003;  // the swing target ends this far below the foothold (contact is made) [m]
  double touchdown_window = 0.7;   // earliest swing phase at which a detected touchdown is accepted
  double max_late = 0.3;           // longest hold of the gait clock waiting for a late touchdown [s]
  double max_step = 0.15;          // |foothold displacement| per step, horizontal [m]
  double com_sway = 0.0;           // (lip_reference = false) CoM shift toward the stance foot in single support (0..1)
  // CoM reference from the footstep schedule with the linear inverted pendulum (D-033): the ZMP reference
  // is at the stance foot (plus the standing CoM offset) in single support and moves linearly between the
  // feet in double support; the divergent component of motion xi = c + c_dot / omega is the bounded
  // backward solution, the CoM its stable forward solution from the reference's own state.
  bool lip_reference = true;
  int preview_steps = 4;           // steps previewed by the DCM recursion (then the plan ends standing)
  // Responsive footholds (D-063; off by default): during a swing the foothold moves by the part of the DCM error that the
  // stance ankle cannot remove before touchdown. LIP: with the CoP held at the sole edge, an error e shrinks to zero within
  // the remaining time T only if |e| <= h (1 - exp(-omega T)), h the CoP half-range; the excess e_x grows to
  // e_x exp(omega T) at touchdown, where moving the foothold (and with it every later support) by that much absorbs it.
  bool responsive_footholds = false;
  double foothold_cop_x = 0.07, foothold_cop_y = 0.02;  // [m] CoP half-range credited to the ankle (heading frame)
  double foothold_max_shift = 0.15;   // [m] largest shift from the planned foothold
  double foothold_min_width = 0.14;   // [m] smallest lateral distance to the stance foot (no crossing, no collision)
  double foothold_max_width = 0.45;   // [m] largest lateral distance to the stance foot
  double foothold_rate = 0.5;         // [m/s] the shift moves no faster (the swing reference stays smooth)
  double foothold_lock_phase = 0.8;   // the foothold is frozen beyond this swing phase
};

struct FootPlan {
  bool stance = true;
  pinocchio::SE3 pose = pinocchio::SE3::Identity();        // stance: foothold; swing: swing target at this time
  Eigen::Vector3d vel = Eigen::Vector3d::Zero(), acc = Eigen::Vector3d::Zero();  // swing target (world)
  double yaw_rate = 0.0, yaw_acc = 0.0;                    // swing target heading rate and acceleration (world z)
  double phase = 0.0;                                      // swing phase in [0, 1] (swing only)
  pinocchio::SE3 foothold = pinocchio::SE3::Identity();    // where this foot stands / will land
};

struct PlanSample {
  std::array<FootPlan, 2> foot;    // [left, right]
  Eigen::Vector3d com = Eigen::Vector3d::Zero(), com_vel = Eigen::Vector3d::Zero();  // CoM reference (world)
  Eigen::Vector3d com_acc = Eigen::Vector3d::Zero();       // LIP: omega^2 (c - zmp) horizontally
  Eigen::Vector3d zmp = Eigen::Vector3d::Zero();           // ZMP reference (ground height)
  double yaw = 0.0, yaw_rate = 0.0;                        // heading reference
  double time_to_liftoff[2] = {1e9, 1e9};                  // [s] until each foot's next lift-off (stance only)
};

struct GaitEvents {
  bool liftoff[2] = {false, false};    // the foot left the planned stance at this update (deactivate contact)
  bool touchdown[2] = {false, false};  // the foot's touchdown was accepted (activate contact at foothold())
  bool late_touchdown_timeout = false;
};

class GaitPlanner {
 public:
  explicit GaitPlanner(GaitSettings settings = {});
  // Start (or restart) the plan at time t from the settled footholds and the CoM (heading from the feet).
  void reset(double t, const pinocchio::SE3& left_sole, const pinocchio::SE3& right_sole, const Eigen::Vector3d& com);
  // Mode changes take effect at the next double support; Stand finishes the current step first.
  void setMode(GaitMode mode) { requested_mode_ = mode; }
  GaitMode mode() const { return mode_; }
  // Commanded planar velocity (Walk): forward vx, lateral vy [m/s] in the heading frame, yaw rate [rad/s].
  void setVelocity(double vx, double vy, double wz) { cmd_ << vx, vy, wz; }

  // Recovery step (D-044): while standing (both feet in stance, not stepping), one step of `side` to `foothold`
  // (flattened to the stance foot's ground height), lifting off `lift_delay` after the last update and swinging for
  // `t_swing` (instead of the gait's); then the planner stands again. Returns false (nothing changed) otherwise.
  bool requestRecoveryStep(int side, const pinocchio::SE3& foothold, double lift_delay, double t_swing);
  bool recoveryStepActive() const { return recovery_.active; }
  // Standing re-anchor (D-049): while standing (Stand requested and in effect, both feet in stance, not stepping, no
  // recovery step), move each foothold by dxy[i] in the ground plane (height and yaw unchanged) and the LIP reference
  // with their mean, so the CoM reference translates with the feet. Returns false (nothing changed) otherwise.
  bool reanchorStanding(const std::array<Eigen::Vector2d, 2>& dxy);
  // A late touchdown is being waited for: the clock is held just before the end of the swing of `side`.
  bool holding(int side) const { return holding_ && !stance_[static_cast<std::size_t>(side)]; }
  // The measured divergent component of motion c + c_dot / omega (world x, y) for responsive footholds; call before update().
  void setMeasuredDcm(const Eigen::Vector2d& xi) {
    xi_ = xi;
    have_xi_ = true;
  }
  double naturalFrequency() const { return omega(); }  // omega of the LIP reference [1/s]
  const Eigen::Vector2d& footholdShift() const { return shift_; }  // applied to the step in progress (world) [m]
  // Advance to time t (non-decreasing). touchdown[i]: the controller's kinematic touchdown detection;
  // sole[i]: the measured sole pose (used for an accepted touchdown).
  GaitEvents update(double t, const std::array<bool, 2>& touchdown, const std::array<pinocchio::SE3, 2>& sole);
  // The plan at absolute time t >= the last update time (const; the MPC samples its whole horizon).
  PlanSample sample(double t) const;

  const pinocchio::SE3& foothold(int side) const { return foothold_[static_cast<std::size_t>(side)]; }
  bool stance(int side) const { return stance_[static_cast<std::size_t>(side)]; }
  int stepIndex() const { return step_; }       // index of the current/next step
  int stepsCompleted() const { return completed_; }
  double gaitTime(double t) const { return t - offset_; }
  const GaitSettings& settings() const { return s_; }

 private:
  struct Step {
    int side = 0;
    double tau_lift = 0.0;
    pinocchio::SE3 from, to;  // lift-off pose and planned foothold
  };
  Step plannedStep(int s) const;                        // step s from the current state (pure)
  double cycle() const { return s_.t_swing + s_.t_double; }
  // LIP reference: piecewise-linear ZMP segments in gait time from tau0 (fixed capacity, no allocation).
  struct ZmpSegment {
    double ta = 0.0, tb = 0.0;
    Eigen::Vector2d pa = Eigen::Vector2d::Zero(), pb = Eigen::Vector2d::Zero();
  };
  static constexpr int kMaxSegments = 24;
  int zmpPlan(double tau0, std::array<ZmpSegment, kMaxSegments>& seg) const;
  // CoM reference (x, y) at gait time tau >= anchor: position, velocity, acceleration and ZMP.
  void lipReference(double tau, Eigen::Vector2d& c, Eigen::Vector2d& cv, Eigen::Vector2d& ca, Eigen::Vector2d& zmp) const;
  double omega() const;

  GaitSettings s_;
  GaitMode mode_ = GaitMode::Stand, requested_mode_ = GaitMode::Stand;
  Eigen::Vector3d cmd_ = Eigen::Vector3d::Zero();
  double offset_ = 0.0;        // tau = t - offset_
  double t_last_ = 0.0;
  double tau_walk0_ = 0.0;     // gait time of the lift-off of step s0_ (the first step of the sequence)
  int s0_ = 0;                 // first step index of the current sequence
  int last_step_ = 0;          // last step to execute (INT_MAX while stepping continues)
  int step_ = 0, completed_ = 0;
  bool stepping_ = false;      // a step sequence is running (mode != Stand or a step is being finished)
  bool holding_ = false;       // waiting for a late touchdown
  double hold_since_ = 0.0;
  std::array<bool, 2> stance_{{true, true}};
  std::array<pinocchio::SE3, 2> foothold_;
  Step current_;               // the step in progress (valid while a foot swings)
  Eigen::Vector2d xi_ = Eigen::Vector2d::Zero(), shift_ = Eigen::Vector2d::Zero();  // responsive footholds (D-063)
  Eigen::Vector3d to_planned_ = Eigen::Vector3d::Zero();  // the step's foothold before any shift
  bool have_xi_ = false;
  void adjustFoothold(double tau, double dt);
  Eigen::Vector3d com0_ = Eigen::Vector3d::Zero();
  struct Recovery {
    bool active = false;
    int step = 0;
    pinocchio::SE3 to = pinocchio::SE3::Identity();
    double t_swing_gait = 0.0;  // the gait's swing duration, restored at the touchdown
  } recovery_;
  double yaw0_ = 0.0;
  Eigen::Vector2d offset_xy_[2];  // nominal sole positions relative to the feet midpoint, heading frame
  Eigen::Vector2d com_offset_xy_ = Eigen::Vector2d::Zero();  // standing CoM relative to the feet midpoint
  Eigen::Vector2d lip_c_ = Eigen::Vector2d::Zero();          // LIP reference anchor: CoM (x, y) at gait time lip_tau_
  double lip_tau_ = 0.0;
  double com_height_ = 0.0;       // standing CoM height above the mean foothold height
};

}  // namespace hc::planning
