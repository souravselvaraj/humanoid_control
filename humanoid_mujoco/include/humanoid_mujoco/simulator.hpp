// Direct MuJoCo plant (M3): deterministic, headless, lockstep. SIMULATION ONLY.
//
// Per physics step (dt = options.timestep, default 1 ms):
//   1. the command due at this time becomes active (commands are delayed by options.command_delay);
//   2. the motor law (common::motorTorque, with the TRUE joint state, as a motor driver with its own
//      encoders) gives the joint torques, clamped to the URDF effort limits, written to ctrl;
//   3. mj_step;
//   4. a hardware-equivalent observation is sampled (joint encoders, applied torque, pelvis IMU) with
//      optional seeded noise and queued; observe() returns the one options.observation_delay old.
// Ground truth (Pinocchio coordinates, foot contact wrenches) is a separate accessor, for evaluation,
// initialization and ground-truth controller development only.
// Plant overrides (joint armature from the Pinocchio model, timestep, integrator, friction) are applied to
// the compiled model and reported by describe(); the committed MJCF is never edited. Armature matters
// numerically too: the motor law's damping is explicit, so kd dt / (link inertia + armature) must stay
// well below 2; without armature the light distal joints violate this (D-025).
#pragma once

#include "humanoid_common/robot_io.hpp"
#include "humanoid_common/motor_law.hpp"
#include "humanoid_common/types.hpp"
#include "humanoid_mujoco/mujoco_model.hpp"
#include "humanoid_mujoco/state_map.hpp"

#include <pinocchio/multibody/model.hpp>

#include <Eigen/Core>

#include <array>
#include <cstdint>
#include <cstdio>
#include <random>
#include <string>
#include <limits>
#include <utility>
#include <vector>

namespace hc::sim {

struct SimulatorOptions {
  double timestep = 0.001;          // physics step and motor-law rate [s] (MJCF default 0.002 is overridden)
  int integrator = mjINT_EULER;     // MJCF default
  double friction = -1.0;           // sliding friction of feet and floor; < 0 keeps the MJCF value (1.0)
  double joint_damping = 0.0;       // plant-only viscous joint damping [N m s/rad] (MJCF: none)
  double joint_friction = 0.0;      // plant-only Coulomb joint friction [N m] (MuJoCo frictionloss; D-075, an assumption until stage 2b)
  double armature = -1.0;           // plant joint armature [kg m^2]; < 0: the controllers' value from the
                                    // Pinocchio model (D-025); >= 0: deliberate plant/model mismatch
  double command_delay = 0.0;       // command -> motor, includes computation if the caller models it [s]
  double observation_delay = 0.0;   // sensor -> controller [s]
  // Noise standard deviations (0 = off). The MJCF's documented sensor noise is gyro 5e-4, accel 1e-2.
  double noise_q = 0.0, noise_dq = 0.0, noise_gyro = 0.0, noise_accel = 0.0, noise_orientation = 0.0;
  uint64_t seed = 1;
  uint64_t noise_seed = 0;          // measurement-noise stream; 0: seed (re-roll controls, D-047)
  // Deliberate plant/model mismatch (robustness experiments; the controllers keep the URDF model):
  double mass_scale = 1.0;          // every body's mass AND inertia scaled by this (mj_setTotalmass)
  double torso_com_dx = 0.0, torso_com_dy = 0.0;  // torso_link CoM shift [m] (its inertia about its CoM unchanged)
  double link_mass_noise = 0.0;     // per body: mass and inertia scaled by (1 + noise N(0,1)), drawn from the seed
  double torque_scale = 1.0;        // the plant's motor torque limits = this x the URDF effort (the controllers keep the URDF's)
  // Constant sensor biases, drawn once from the seed (standard deviations): encoders [rad], gyro [rad/s],
  // accelerometer [m/s^2], orientation [rad] (a fixed body-frame rotation of the IMU quaternion).
  double bias_q = 0.0, bias_gyro = 0.0, bias_accel = 0.0, bias_orientation = 0.0;
  // Fixed bias offsets added to the drawn ones (controlled experiments, D-047): gyro [rad/s], accelerometer [m/s^2],
  // orientation [rad] (rotation vector of the body-frame rotation), all in the IMU frame.
  Eigen::Vector3d bias_gyro_offset = Eigen::Vector3d::Zero(), bias_accel_offset = Eigen::Vector3d::Zero(),
                  bias_orientation_offset = Eigen::Vector3d::Zero();
  // Time-varying IMU biases (D-057): random walks of the gyro and accelerometer biases from their drawn values, densities
  // [rad/s/sqrt(s)] and [m/s^2/sqrt(s)], per physics step, from their own seeded generator (0: constant biases; the other
  // noise sequences are unchanged either way).
  double bias_gyro_walk = 0.0, bias_accel_walk = 0.0;
  // Measured on the physical robot (2026-12-16, D-071). imu_rotation_offset [rad]: the gyro and accelerometer triads are rotated
  // by this rotation vector against the frame of the IMU's quaternion (reading = Exp(offset)^T x value in the quaternion's
  // frame). imu_noise_window: gyro and accelerometer noise averaged over this many samples at unchanged standard deviation
  // (filtered sensors: noise correlated over a few ms); 1: white.
  Eigen::Vector3d imu_rotation_offset = Eigen::Vector3d::Zero();
  int imu_noise_window = 1;
  bool fixed_base = false;          // the base held near where reset() put it by a stiff spring and damper and its weight, as a
                                    // support or harness carries a hanging robot (D-073); the joints move freely
  Eigen::VectorXd bias_q_offset;   // [rad] fixed encoder offsets per joint (model order; empty: none), added to the drawn ones
  double bias_dq = 0.0;             // [rad/s] constant offset per joint of the measured velocity (the robot's read 2 to 5 mrad/s at
                                    // rest), standard deviation, drawn from the seed by its own generator
  // Plant joint-range limits (D-051 experiments): MuJoCo enforces the MJCF ranges with a SOFT constraint (solref,
  // solimp), not a rigid stop. false disables them (does the controller's recovery rely on the plant's limit reaction?).
  bool joint_limits = true;
  // A HOIST (D-075; an assumption, the lab's support is unknown): a rope from an anchor to a point on a body. It only pulls:
  // tension = clamp(k (d - L) + c d', 0, max_tension), d the distance anchor to attachment. The anchor is rope_anchor_height
  // above the attachment point at reset(); L(t) = L_taut + lowering(t), L_taut the length at which the rope carries the whole
  // weight at reset (k (d0 - L_taut) = m g). Lowering the support = a positive lowering. max_tension = s m g: a counterweight
  // that carries at most the share s; infinite: a plain rope. Its horizontal pull is a pendulum's (the rope's angle); the
  // attachment above the CoM makes the hanging robot upright by itself. Not with fixed_base.
  bool rope = false;
  std::string rope_body = "torso_link";
  Eigen::Vector3d rope_offset = Eigen::Vector3d(0.0, 0.0, 0.25);  // in the body frame [m]
  // > 0: the attachment instead this far straight above the whole robot's centre of mass at reset() (a harness adjusted so that
  // the robot in its reset posture hangs upright) [m]
  double rope_above_com = 0.0;
  double rope_anchor_height = 1.5;   // [m]
  double rope_k = 2e4, rope_c = 400; // [N/m], [N s/m]
  double rope_max_tension = std::numeric_limits<double>::infinity();  // [N]
  std::vector<std::pair<double, double>> rope_lowering;  // (t [s], lowering [m]) piecewise linear, constant after the last
};

struct GroundTruth {
  double t = 0.0;
  Eigen::VectorXd q, v;                          // Pinocchio coordinates (nq 30, nv 29)
  Eigen::Matrix<double, 6, 1> foot_wrench[2];    // [f; tau] on each foot from the ground, world axes,
                                                 // about that foot's sole reference point (RobotModel)
  int foot_contacts[2] = {0, 0};                 // active sphere contacts per foot
  int other_contacts = 0;                        // every other contact (self-collision, knee/hand/torso on the floor)
  double rope_tension = 0.0;                     // [N] the hoist's (0 without one)
  double rope_lowering = 0.0;                    // [m] its lowering in effect
};

class Simulator {
 public:
  // `pm` must be the Pinocchio model of the same robot (joint order of all common:: arrays) with the
  // frames "left_sole"/"right_sole" (model::RobotModel adds them); `effort` its URDF effort limits.
  Simulator(const std::string& mjcf, const std::string& mesh_dir, const pinocchio::Model& pm,
            const Eigen::VectorXd& effort, const SimulatorOptions& options);
  ~Simulator() { closeLog(); }
  Simulator(const Simulator&) = delete;
  Simulator& operator=(const Simulator&) = delete;

  void reset(const Eigen::VectorXd& q, const Eigen::VectorXd& v);  // Pinocchio coordinates; time 0
  void setCommand(const common::MotorCommand& cmd);                // takes effect after command_delay
  void step();                                                     // one physics step
  void advance(double duration);                                   // steps until time + duration
  // External wrench on a body's CoM in world axes [f; tau] (pushes), held until changed.
  void setExternalWrench(const std::string& body, const Eigen::Matrix<double, 6, 1>& wrench);

  const common::RobotObservation& observe() const;  // delayed, noisy, hardware-equivalent
  GroundTruth groundTruth() const;
  double time() const { return d_->time; }
  int64_t steps() const { return steps_; }
  const mjModel& model() const { return *m_; }
  const mjData& data() const { return *d_; }
  const StateMap& stateMap() const { return map_; }
  std::string describe() const;                // plant options in effect (for logs)
  // The sensor biases in effect (drawn + fixed offsets). EVALUATION ONLY: never an estimator's input.
  const Eigen::Vector3d& biasGyro() const { return bias_gyro_; }
  const Eigen::Vector3d& biasAccel() const { return bias_accel_; }
  const Eigen::Vector3d& biasOrientation() const { return bias_ori_; }
  const Eigen::VectorXd& biasJoints() const { return bias_q_; }
  // Joint-limit constraint torque per actuated joint (model order) of the last step [N m]: MuJoCo's efc forces of the
  // joint-range constraints (diagnostics; allocation-free into `out` of size nj).
  void jointLimitTorques(Eigen::VectorXd& out) const;
  // The current contacts that are not foot-on-floor, as "bodyA <-> bodyB" (diagnostics; allocates).
  std::vector<std::string> otherContactPairs() const;

  // Replay log: every `decimation` steps, the time and qpos as float64 (binary, header "HCQPOS1").
  void openLog(const std::string& path, int decimation);
  void closeLog();

 private:
  void sample();  // queue an observation at the current time
  MjModelPtr m_;
  MjDataPtr d_;
  StateMap map_;
  Eigen::VectorXd effort_, q_meas_, dq_meas_, tau_;
  SimulatorOptions opt_;
  int64_t steps_ = 0;
  int foot_body_[2] = {-1, -1};
  Eigen::Vector3d sole_offset_[2];  // sole reference point in the ankle_roll body frame (from pm)
  // Delay lines (fixed capacity, allocated in the constructor).
  struct TimedCommand { double t_apply; common::MotorCommand cmd; };
  std::vector<TimedCommand> cmd_queue_;
  std::size_t cmd_head_ = 0, cmd_count_ = 0;
  common::MotorCommand active_;
  std::vector<common::RobotObservation> obs_ring_;
  std::size_t obs_next_ = 0, obs_count_ = 0;
  int obs_delay_steps_ = 0;
  uint64_t seq_ = 0;
  std::mt19937_64 rng_;
  std::mt19937_64 walk_rng_;  // bias random walks (D-057)
  Eigen::Vector3d bias_gyro0_ = Eigen::Vector3d::Zero(), bias_accel0_ = Eigen::Vector3d::Zero();  // biases at reset
  Eigen::VectorXd bias_q_, bias_dq_;
  std::array<double, 7> base_q0_{};  // MuJoCo free joint at reset (fixed_base)
  int rope_body_ = -1;
  Eigen::Vector3d rope_anchor_ = Eigen::Vector3d::Zero();
  double rope_taut_ = 0.0, rope_d_prev_ = -1.0, rope_tension_ = 0.0, rope_lowering_now_ = 0.0;
  Eigen::Vector3d ropePoint() const;  // the attachment point in world coordinates
  Eigen::Vector3d bias_gyro_ = Eigen::Vector3d::Zero(), bias_accel_ = Eigen::Vector3d::Zero(), bias_ori_ = Eigen::Vector3d::Zero();
  void applyBiases(common::RobotObservation& o) const;
  void rotateImu(common::RobotObservation& o) const;
  Eigen::Matrix<double, 6, Eigen::Dynamic> imu_white_;  // the last imu_noise_window white samples (gyro, accelerometer)
  int imu_site_ = -1, gyro_adr_ = -1, accel_adr_ = -1;
  std::FILE* log_ = nullptr;
  int log_decimation_ = 1;
};

// RobotIO over the lockstep Simulator (the caller advances simulated time): read() returns the delayed
// hardware-equivalent observation, write() queues the command with the simulator's actuation delay.
class MujocoRobotIO final : public common::RobotIO {
 public:
  explicit MujocoRobotIO(Simulator& sim) : sim_(sim) {}
  bool read(common::RobotObservation& o) override {
    o = sim_.observe();
    return true;
  }
  void write(const common::MotorCommand& c) override { sim_.setCommand(c); }
  const std::vector<std::string>& jointNames() const override { return sim_.stateMap().jointNames(); }

 private:
  Simulator& sim_;
};

}  // namespace hc::sim
