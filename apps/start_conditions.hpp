// The locomotion controller's start conditions (shared by g1_dds_control and g1_commissioning_sim; D-074, D-075). Only the
// standing posture has been tested as a start: joints within kStartPosture of it, upright within kStartTilt, every joint
// slower than kStartVelocity, both soles at one height within kStartSoles, no motor fault. The state the controller starts
// from: the base orientation from the IMU (w, x, y, z), the joints from the encoders, the height from the soles on z = 0.
#pragma once

#include "humanoid_common/types.hpp"
#include "humanoid_model/robot_model.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea.hpp>

#include <Eigen/QR>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace hc::apps {

constexpr double kStartPosture = 0.10, kStartTilt = 0.10, kStartVelocity = 0.5, kStartSoles = 0.02;  // [rad, rad, rad/s, m]

class StartConditions {
 public:
  StartConditions(const model::RobotModel& robot, const Eigen::VectorXd& q_nominal) : robot_(robot), q_nominal_(q_nominal), data_(robot.model()) {
    st_.q.setZero(robot.model().nq);
    st_.v.setZero(robot.model().nv);
  }

  // The start state from a measurement (Pinocchio q: quaternion x, y, z, w); returns the height difference of the soles [m].
  double startState(const common::RobotObservation& o, common::RobotState& st) {
    // No allocation once `st` has the model's sizes (problem() runs in the control loop of the supported start, D-075). The
    // model's joints are all revolute (nq = 7 + joints): its neutral configuration is zero but for the quaternion's w.
    st.valid = true;
    st.q.resize(robot_.model().nq);
    st.v.resize(robot_.model().nv);
    st.q.setZero();
    st.v.setZero();
    st.q.segment<4>(3) << o.imu.quat_wxyz(1), o.imu.quat_wxyz(2), o.imu.quat_wxyz(3), o.imu.quat_wxyz(0);
    st.q.tail(robot_.kNj) = o.joints.q;
    pinocchio::framesForwardKinematics(robot_.model(), data_, st.q);
    const double left = data_.oMf[robot_.soleFrame(model::Side::Left)].translation().z(), right = data_.oMf[robot_.soleFrame(model::Side::Right)].translation().z();
    st.q(2) = -0.5 * (left + right);
    return std::abs(left - right);
  }
  // The first condition that does not hold (a static string), or nullptr; detail() has the numbers.
  const char* problem(const common::RobotObservation& o, bool motor_fault) {
    common::RobotState& st = st_;
    const double soles = startState(o, st);
    if (soles > kStartSoles) {
      std::snprintf(detail_, sizeof detail_, "the soles differ by %.0f mm in height", 1e3 * soles);
      return "not standing on both feet";
    }
    Eigen::Index worst = 0;
    const double off = (o.joints.q - q_nominal_.tail(robot_.kNj)).cwiseAbs().maxCoeff(&worst), moving_joint = o.joints.dq.cwiseAbs().maxCoeff();
    tilt_ = std::acos(std::clamp(1.0 - 2.0 * (st.q(3) * st.q(3) + st.q(4) * st.q(4)), -1.0, 1.0));
    std::snprintf(detail_, sizeof detail_, "largest joint offset %.3f rad at %s, tilt %.3f rad, fastest joint %.2f rad/s", off,
                  robot_.jointNames()[static_cast<std::size_t>(worst)].c_str(), tilt_, moving_joint);
    return off > kStartPosture ? "not in the standing posture" : tilt_ > kStartTilt ? "not upright" : moving_joint > kStartVelocity ? "joints are moving"
           : motor_fault ? "a motor reports a fault code" : nullptr;
  }
  const char* detail() const { return detail_; }
  double tilt() const { return tilt_; }  // of the last problem() call [rad]

 private:
  const model::RobotModel& robot_;
  Eigen::VectorXd q_nominal_;
  pinocchio::Data data_;
  common::RobotState st_;
  char detail_[200] = "";
  double tilt_ = 0.0;
};

// The estimator's readiness for a handover (D-075): its tilt agrees with the IMU's own quaternion within 0.05 rad and its base speed
// is below 0.1 m/s, both low-passed over 0.2 s. (The robot's IMU quaternion frame is 18 mrad off its sensor triads, D-071: a bound
// of 0.02 rad flickered with that offset and the noise.) Quaternions: Pinocchio (x, y, z, w) for the state, (w, x, y, z) the IMU's.
class EstimatorReadiness {
 public:
  bool update(const Eigen::VectorXd& q, const Eigen::VectorXd& v, const Eigen::Vector4d& imu_wxyz, double dt) {
    const double tilt_state = std::acos(std::clamp(1.0 - 2.0 * (q(3) * q(3) + q(4) * q(4)), -1.0, 1.0));
    const double tilt_imu = std::acos(std::clamp(1.0 - 2.0 * (imu_wxyz(1) * imu_wxyz(1) + imu_wxyz(2) * imu_wxyz(2)), -1.0, 1.0));
    const double a = dt / (0.2 + dt);
    tilt_diff_ += a * (std::abs(tilt_state - tilt_imu) - tilt_diff_);
    speed_ += a * (v.head<3>().norm() - speed_);
    return tilt_diff_ <= 0.05 && speed_ <= 0.1;
  }

 private:
  double tilt_diff_ = 1.0, speed_ = 1.0;  // not ready until shown otherwise
};

// The share of the robot's weight its feet carry while the posture stage holds the standing posture (D-075), estimated from the
// knees' torque: the knee needs tau_air (feet free, the pelvis held: gravity of the shank and foot) and tau_stand (both feet carry
// the whole weight, static, the least-norm contact wrenches balancing the base); share = (tau - tau_air) / (tau_stand - tau_air),
// averaged over both knees and low-passed (0.2 s). tau: the torque the posture command asks of the knee at the measured state (its
// PD; the motors apply that law). An estimate from the model: no foot force is measured on this robot.
class FootLoadEstimate {
 public:
  FootLoadEstimate(const model::RobotModel& robot, const Eigen::VectorXd& q_nominal) {
    pinocchio::Data d(robot.model());
    const Eigen::VectorXd g = pinocchio::computeGeneralizedGravity(robot.model(), d, q_nominal);
    pinocchio::computeJointJacobians(robot.model(), d, q_nominal);
    pinocchio::updateFramePlacements(robot.model(), d);
    Eigen::MatrixXd J(12, robot.model().nv), Jf(6, robot.model().nv);
    for (int i = 0; i < 2; ++i) {
      Jf.setZero();
      pinocchio::getFrameJacobian(robot.model(), d, robot.soleFrame(static_cast<model::Side>(i)), pinocchio::LOCAL_WORLD_ALIGNED, Jf);
      J.middleRows(6 * i, 6) = Jf;
    }
    const Eigen::VectorXd f = J.leftCols(6).transpose().completeOrthogonalDecomposition().solve(g.head(6));
    const Eigen::VectorXd stand = g.tail(robot.kNj) - J.rightCols(robot.kNj).transpose() * f;
    knee_[0] = robot.jointIndexQ("left_knee_joint") - 7;  // the joint's index in the model's joint order (revolute joints only)
    knee_[1] = robot.jointIndexQ("right_knee_joint") - 7;
    for (int i = 0; i < 2; ++i) air_[i] = g(6 + knee_[i]), stand_[i] = stand(knee_[i]);
  }
  // One tick (dt [s]) with the posture command and the measured joints; returns the low-passed share.
  double update(const common::MotorCommand& c, const common::JointState& j, double dt) {
    double s = 0.0;
    for (int i = 0; i < 2; ++i) {
      const Eigen::Index k = knee_[i];
      const double tau = c.tau_ff(k) + c.kp(k) * (c.q_des(k) - j.q(k)) + c.kd(k) * (c.dq_des(k) - j.dq(k));
      s += 0.5 * (tau - air_[i]) / (stand_[i] - air_[i]);
    }
    share_ += (dt / (0.2 + dt)) * (std::clamp(s, -0.5, 1.5) - share_);
    return share_;
  }
  double share() const { return share_; }
  double air(int i) const { return air_[i]; }
  double stand(int i) const { return stand_[i]; }

 private:
  Eigen::Index knee_[2] = {0, 0};
  double air_[2] = {0, 0}, stand_[2] = {0, 0}, share_ = 0.0;
};

}  // namespace hc::apps
