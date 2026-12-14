// Floating-base state estimator interface (PLAN §7: two implementations, D-048):
//   KinematicKf     - the M5 baseline: orientation and angular velocity copied from the IMU, linear KF on (p, v, feet);
//   ErrorStateEkf   - bias-aware error-state EKF: orientation, velocity, position, feet, gyro and accelerometer biases.
// Both take the G1's sensors only (encoders, pelvis IMU) and the controller's contact confidence (no foot force
// sensors), publish Pinocchio-convention states with the time stamp of their last accepted observation, and are
// allocation-free after construction. Ground truth is used only for initialization and evaluation.
#pragma once

#include "humanoid_common/types.hpp"

#include <Eigen/Core>

#include <array>

namespace hc::estimation {

// Why the last update() did not use its observation (static strings; "" = used), and robustness counters.
struct EstimatorStatus {
  bool initialized = false;
  bool valid = false;                // state().valid
  const char* rejected = "";         // "not initialized" | "invalid observation" | "non-increasing time stamp" |
                                     // "observation gap" | "non-finite update"
  long accepted = 0, rejected_count = 0;
  long decomposition_failures = 0;   // innovation covariance not positive definite: that update skipped
  std::array<long, 2> gated{{0, 0}}; // per foot: measurement blocks rejected by the innovation gate
  std::array<double, 2> nis{{0.0, 0.0}};  // last normalized innovation squared per foot (0: not measured)
  double max_nis = 0.0;              // largest NIS of a measured foot since reset (diagnostics)
  // Extrapolation across missing or invalid observations (D-050).
  long extrapolations = 0;           // extrapolate() calls that produced a valid state
  long extrapolation_refusals = 0;   // ... refused (beyond max_extrapolation, not initialized, invalid)
  double last_extrapolation = 0.0;   // [s] interval of the last extrapolation
  double extrapolated_velocity_std = 0.0;  // [m/s] largest base-velocity standard deviation of the last extrapolation
};

class StateEstimator {
 public:
  virtual ~StateEstimator() = default;
  // Initialize at base position p_b and world velocity v_b with this observation (orientation from its IMU).
  virtual void reset(const Eigen::Vector3d& p_b, const Eigen::Vector3d& v_b, const common::RobotObservation& obs) = 0;
  // One observation; confidence per foot in [0, 1] from the controller's contact set. Never throws on bad data:
  // an unusable observation is counted in status().rejected and leaves the estimate unchanged (it ages).
  virtual void update(const common::RobotObservation& obs, const std::array<double, 2>& confidence) = 0;
  // Pinocchio conventions: q = (p, quaternion (x, y, z, w), q_j), v = (LOCAL linear, LOCAL angular, dq_j).
  virtual const common::RobotState& state() const = 0;
  virtual const EstimatorStatus& status() const = 0;
  // Bounded extrapolation (D-050): the state at t_ns predicted from the last ACCEPTED observation, its IMU sample held
  // (zero-order hold) and the joints advanced by their last velocities, with the covariance propagated over the
  // interval. The filter itself is not changed (a later valid observation updates it from its last accepted one).
  // out: t_ns = t_ns, measurement_t_ns = the last accepted observation's, extrapolated = true; valid only if the
  // interval is in [0, max_extrapolation] and the propagated base-velocity standard deviation is within the estimator's
  // bound. Returns out.valid. Allocation-free when out has the model's sizes.
  virtual bool extrapolate(int64_t t_ns, common::RobotState& out) = 0;
};

}  // namespace hc::estimation
