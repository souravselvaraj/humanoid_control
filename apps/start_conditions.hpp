// The locomotion controller's start conditions (shared by g1_dds_control and g1_commissioning_sim; D-074, D-075). Only the
// standing posture has been tested as a start: joints within kStartPosture of it, upright within kStartTilt, every joint
// slower than kStartVelocity, both soles at one height within kStartSoles, no motor fault. The state the controller starts
// from: the base orientation from the IMU (w, x, y, z), the joints from the encoders, the height from the soles on z = 0.
#pragma once

#include "humanoid_common/types.hpp"
#include "humanoid_model/robot_model.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>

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

}  // namespace hc::apps
