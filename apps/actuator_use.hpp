// What a run asks of the motors, against what Unitree publishes about them (D-072; diagnostics, changes nothing).
//
// Per joint: peak torque and speed, and the torque as a share of the motor's torque-speed curve at the speed of that moment.
// The curves are Unitree's test data in unitree_rl_lab (commit 4960b84, assets/robots/unitree_actuators.py):
//   Y1 peak torque with torque and speed in the same direction, Y2 in opposite directions, constant up to the speed X1, then
//   falling linearly to zero at the no-load speed X2.
// Which motor drives which joint: the G1 23-DoF configuration in the same repository (assets/robots/unitree.py), consistent with
// the gear ratios {14.3, 22.5} that unitree_ros gives for mode_machine 4.
//
// Ankles: two N5020-16 motors drive pitch and roll together through a parallel linkage whose geometry is not published. Known are
// only the limits of one axis at a time: 35 N m and 30 rad/s (unitree_ros since 2025-03-27, commit 5ae4fa5; 50 N m and 37 rad/s
// before). If the torques that the pair of motors can produce form a convex set (they do at any fixed ankle angle: the linear
// image of the two motors' ranges) that contains +-35 on each axis, then it contains the diamond |pitch| / 35 + |roll| / 35 <= 1.
// So a torque pair inside the diamond is feasible whatever the linkage is; one outside it may or may not be.
#pragma once

#include "humanoid_common/types.hpp"
#include "humanoid_model/robot_model.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace hc::apps {

class ActuatorUse {
 public:
  struct Curve {
    const char* motor;
    double x1, x2, y1, y2;  // [rad/s], [rad/s], [N m], [N m]
  };
  static constexpr double kAnkleTorque = 35.0, kAnkleSpeed = 30.0;

  explicit ActuatorUse(const model::RobotModel& robot) : names_(robot.jointNames()), use_(names_.size()) {
    for (std::size_t j = 0; j < names_.size(); ++j) {
      const std::string& n = names_[j];
      auto is = [&](const char* s) { return n.find(s) != std::string::npos; };
      if (is("ankle")) curve_.push_back(nullptr);
      else if (is("hip_roll") || is("knee")) curve_.push_back(&kN7520_22);
      else if (is("hip") || is("waist")) curve_.push_back(&kN7520_14);
      else curve_.push_back(&kN5020);
      if (n == "left_ankle_pitch_joint") pitch_[0] = j;
      if (n == "left_ankle_roll_joint") roll_[0] = j;
      if (n == "right_ankle_pitch_joint") pitch_[1] = j;
      if (n == "right_ankle_roll_joint") roll_[1] = j;
    }
  }
  // tau: the torque at the joints, dq: their speeds, at one control tick.
  void add(const common::RobotObservation& obs) {
    if (obs.joints.tau.size() != static_cast<Eigen::Index>(names_.size())) return;
    ++ticks_;
    for (std::size_t j = 0; j < names_.size(); ++j) {
      const double tau = obs.joints.tau(static_cast<Eigen::Index>(j)), w = obs.joints.dq(static_cast<Eigen::Index>(j));
      Use& u = use_[j];
      u.torque = std::max(u.torque, std::abs(tau));
      u.speed = std::max(u.speed, std::abs(w));
      u.curve.add(std::abs(tau) / available(j, tau, w));
    }
    for (std::size_t s = 0; s < 2; ++s) {
      auto at = [&](const Eigen::VectorXd& v, std::size_t j) { return std::abs(v(static_cast<Eigen::Index>(j))); };
      ankle_torque_[s].add((at(obs.joints.tau, pitch_[s]) + at(obs.joints.tau, roll_[s])) / kAnkleTorque);
      ankle_speed_[s].add((at(obs.joints.dq, pitch_[s]) + at(obs.joints.dq, roll_[s])) / kAnkleSpeed);
    }
  }
  void print() const {
    std::printf("actuator use (peak torque [N m], peak speed [rad/s], share of the published limit at that speed: peak, ticks above 1, longest run of them):");
    for (std::size_t j = 0; j < names_.size(); ++j)
      std::printf(" %s=%.2f,%.2f,%.3f,%ld,%ld", names_[j].c_str(), use_[j].torque, use_[j].speed, use_[j].curve.peak, use_[j].curve.above, use_[j].curve.longest);
    for (std::size_t s = 0; s < 2; ++s)
      std::printf(" %s_ankle_pair=%.3f,%.3f,%.3f,%ld,%ld", s == 0 ? "left" : "right", ankle_torque_[s].peak, ankle_speed_[s].peak, ankle_torque_[s].peak, ankle_torque_[s].above, ankle_torque_[s].longest);
    std::printf(" ticks=%ld\n", ticks_);
  }

 private:
  struct Share {
    double peak = 0.0;
    long above = 0, longest = 0, run = 0;
    void add(double x) {
      peak = std::max(peak, x);
      run = x > 1.0 ? run + 1 : 0;
      above += x > 1.0;
      longest = std::max(longest, run);
    }
  };
  struct Use {
    double torque = 0.0, speed = 0.0;
    Share curve;
  };
  double available(std::size_t j, double tau, double w) const {
    const Curve* c = curve_[j];
    if (c == nullptr) return std::abs(w) < kAnkleSpeed ? kAnkleTorque : 1e-9;
    const double top = tau * w > 0.0 ? c->y1 : c->y2, s = std::abs(w);
    return std::max(1e-9, s <= c->x1 ? top : top * (c->x2 - s) / (c->x2 - c->x1));
  }
  static constexpr Curve kN7520_14{"N7520-14.3", 22.63, 35.52, 71.0, 83.3}, kN7520_22{"N7520-22.5", 14.5, 22.7, 111.0, 131.0}, kN5020{"N5020-16", 30.86, 40.13, 24.8, 31.9};
  std::vector<std::string> names_;
  std::vector<const Curve*> curve_;
  std::vector<Use> use_;
  std::array<std::size_t, 2> pitch_{}, roll_{};
  std::array<Share, 2> ankle_torque_, ankle_speed_;
  long ticks_ = 0;
};

}  // namespace hc::apps
