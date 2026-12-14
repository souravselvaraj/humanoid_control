// Canonical data exchanged between robot I/O backends (MuJoCo, Unitree hardware) and controllers.
// Robot-independent: joint arrays are sized at initialization (no fixed joint count) and are in the
// controller's model joint order (Pinocchio order); a backend maps its own slots/actuators BY NAME.
// Assignment between equally sized vectors does not allocate, so these types can be reused on the
// real-time path once initialized.
//
// Units SI. Time stamps are int64 nanoseconds of the backend's clock (simulation time in simulation).
// IMU quaternion (w, x, y, z) as delivered by the Unitree IMU and MuJoCo; gyro and accelerometer in the
// IMU frame; the accelerometer measures specific force (a - g: +9.81 m/s^2 along "up" at rest).
#pragma once

#include <Eigen/Core>

#include <cmath>
#include <cstdint>

namespace hc::common {

struct JointState {
  Eigen::VectorXd q, dq, tau;  // position [rad], velocity [rad/s], torque estimate [N m]
  void resize(int n) {
    q.setZero(n);
    dq.setZero(n);
    tau.setZero(n);
  }
};

struct ImuMeasurement {
  Eigen::Vector4d quat_wxyz = Eigen::Vector4d(1, 0, 0, 0);  // orientation of the IMU frame in the world
  Eigen::Vector3d gyro = Eigen::Vector3d::Zero();           // angular velocity, IMU frame [rad/s]
  Eigen::Vector3d accel = Eigen::Vector3d::Zero();          // specific force, IMU frame [m/s^2]
};

// What a controller can measure on the robot: no base position/velocity, no contact forces.
struct RobotObservation {
  int64_t t_ns = 0;  // sensor time of the measurement
  uint64_t seq = 0;
  JointState joints;
  ImuMeasurement imu;  // pelvis IMU
};

// Unitree MotorCmd semantics per joint: tau = tau_ff + kp (q_des - q) + kd (dq_des - dq), evaluated by the
// motor driver with its own fresh measurements and clamped to the actuator limit (motor_law.hpp).
struct MotorCommand {
  int64_t t_ns = 0;  // controller time at which the command was computed
  uint64_t seq = 0;
  Eigen::VectorXd q_des, dq_des, kp, kd, tau_ff;
  void resize(int n) {
    q_des.setZero(n);
    dq_des.setZero(n);
    kp.setZero(n);
    kd.setZero(n);
    tau_ff.setZero(n);
  }
};

// Floating-base state in Pinocchio coordinates: q = [p; quat (x,y,z,w); q_j], v = [v_B; w_B; dq_j]
// (base velocity LOCAL). Its origin is always explicit: estimated, or simulation ground truth (debugging
// and evaluation only).
struct RobotState {
  enum class Source { Estimated, GroundTruth };
  int64_t t_ns = 0;                // the time this state refers to
  // The time of the newest measurement in it (D-050): earlier than t_ns while the state is extrapolated across missing
  // or invalid observations; 0 = t_ns (a state made from a measurement at t_ns, e.g. ground truth).
  int64_t measurement_t_ns = 0;
  bool extrapolated = false;       // predicted from the last valid measurement (no measurement at t_ns)
  Eigen::VectorXd q, v;
  Source source = Source::Estimated;
  bool valid = false;
};
inline int64_t measurementTime(const RobotState& s) { return s.measurement_t_ns != 0 ? s.measurement_t_ns : s.t_ns; }

// A state a controller may run Pinocchio on: flagged valid, the expected sizes, finite, unit base quaternion
// (|q_base| within quat_tol). The safety supervisor's checkpoint 2 additionally checks the time stamp; this is
// the controllers' own guard (defense in depth, review finding 3).
inline bool stateUsable(const RobotState& s, Eigen::Index nq, Eigen::Index nv, double quat_tol = 1e-6) {
  return s.valid && s.q.size() == nq && s.v.size() == nv && s.q.allFinite() && s.v.allFinite() &&
         std::abs(s.q.template segment<4>(3).norm() - 1.0) <= quat_tol;
}

// Activation of one contact (identity = index into the controller's contact list).
struct ContactState {
  bool active = false;
  double confidence = 0.0;    // [0, 1]
  int64_t t_change_ns = 0;    // last activation change
};

}  // namespace hc::common
