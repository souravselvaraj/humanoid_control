// Controlled state-estimation errors for the feedback-sensitivity study (D-058; simulation diagnostics, lockstep).
//
// An error is injected into a copy of the true state, for chosen consumers. Conventions:
//  - tilt errors roll, pitch [rad]: the world rotation vector E = Rz(yaw) (roll, pitch, 0), R_est = exp(E) R_true, i.e.
//    roll about the heading's x axis and pitch about its y axis (heading from the true base yaw);
//  - the base position follows a pivot: "stance" (the confidence-weighted stance soles keep their estimated position, as
//    for an estimator anchored by foot-at-rest measurements; measured for the EKF: 0.65-0.85 m/rad) or "base";
//  - velocity errors vx, vy, vz [m/s] are added to the LOCAL linear velocity; a tilt error leaves the LOCAL velocity
//    unchanged (leg odometry is a body-frame measurement);
//  - angular-rate errors wx, wy, wz [rad/s] LOCAL.
#pragma once

#include "humanoid_common/types.hpp"
#include "humanoid_model/robot_model.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/spatial/explog.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <deque>
#include <fstream>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace hc::apps {

inline Eigen::Matrix3d quatRot(const Eigen::VectorXd& q) {
  return Eigen::Quaterniond(q(6), q(3), q(4), q(5)).normalized().toRotationMatrix();  // Pinocchio (x, y, z, w)
}
inline void setQuat(Eigen::VectorXd& q, const Eigen::Matrix3d& R) {
  const Eigen::Quaterniond r(R);
  q.segment<4>(3) << r.x(), r.y(), r.z(), r.w();
}

constexpr int kErrAxes = 8;  // roll pitch vx vy vz wx wy wz
inline int errAxis(const std::string& n) {
  static const char* names[kErrAxes] = {"roll", "pitch", "vx", "vy", "vz", "wx", "wy", "wz"};
  for (int i = 0; i < kErrAxes; ++i)
    if (n == names[i]) return i;
  throw std::runtime_error("unknown error axis " + n + " (roll pitch vx vy vz wx wy wz)");
}

struct ErrorSpec {
  int axis = 0;
  std::string kind;      // bias | sine | noise | stance | delay
  double amp = 0.0;      // [rad], [m/s], [rad/s]; noise: standard deviation; delay: unused
  double param = 0.0;    // sine: frequency [Hz]; noise: hold time [s] (0: every tick); stance: smoothing time constant [s]; delay: [s]
  double held = 0.0, next = -1.0;
};

class StateErrorInjector {
 public:
  std::vector<ErrorSpec> specs;
  double t_on = 1.0, ramp = 0.5;   // [s] errors ramp in linearly
  double t_off = 1e9;              // [s] errors vanish at once (impulse responses)
  bool pivot_stance = true;
  double replay_shift = 0.0, replay_gain = 1.0;
  unsigned replay_mask = 0;        // bit i: axis i from the replay file

  void seed(unsigned s) { rng_.seed(s); }
  bool any() const { return !specs.empty() || replay_mask != 0; }

  void loadReplay(const std::string& file, const std::string& axes) {
    std::ifstream f(file);
    if (!f) throw std::runtime_error("cannot open " + file);
    std::string line;
    std::getline(f, line);
    while (std::getline(f, line)) {
      std::stringstream ss(line);
      std::string c;
      std::array<double, 1 + kErrAxes> r{};
      for (double& x : r) {
        if (!std::getline(ss, c, ',')) throw std::runtime_error("error replay: short row in " + file);
        x = std::stod(c);
      }
      replay_.push_back(r);
    }
    std::stringstream ss(axes);
    std::string a;
    while (std::getline(ss, a, ',')) replay_mask |= 1u << errAxis(a);
  }

  // The error values of this tick. contact: the controller's contact set (phase for "stance"); qt, vt: the true state.
  const std::array<double, kErrAxes>& tick(double t, const std::array<bool, 2>& contact, const Eigen::VectorXd& qt, const Eigen::VectorXd& vt) {
    const double g = t >= t_off ? 0.0 : std::clamp((t - t_on) / std::max(ramp, 1e-9), 0.0, 1.0);
    e_.fill(0.0);
    const Eigen::Matrix3d R = quatRot(qt);
    const double yaw = std::atan2(R(1, 0), R(0, 0));
    const Eigen::Matrix3d Rt = Eigen::AngleAxisd(-yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() * R;  // tilt part
    hist_.push_back({t, Rt, vt.head<6>()});
    while (hist_.size() > 400) hist_.pop_front();
    for (ErrorSpec& s : specs) {
      double x = 0.0;
      if (s.kind == "bias") x = s.amp;
      else if (s.kind == "sine") x = s.amp * std::sin(2.0 * M_PI * s.param * t);
      else if (s.kind == "noise") {
        if (t >= s.next - 1e-9) {
          s.held = s.amp * normal_(rng_);
          s.next = t + s.param;
        }
        x = s.held;
      } else if (s.kind == "stance") {  // + in left single support, - in right, holding through double support
        if (contact[0] != contact[1]) s.next = contact[0] ? 1.0 : -1.0;
        const double target = s.next == -1.0 || s.next == 1.0 ? s.next : 0.0;
        s.held += (target - s.held) * std::min(1.0, 0.002 / std::max(s.param, 0.002));
        x = s.amp * s.held;
      } else if (s.kind == "delay") {
        const Past& p = past(t - s.param * g);
        if (s.axis <= 1) {
          const Eigen::Vector3d th = pinocchio::log3(Eigen::Matrix3d(p.tilt * Rt.transpose()));
          e_[static_cast<std::size_t>(s.axis)] += th(s.axis);
        } else {
          e_[static_cast<std::size_t>(s.axis)] += p.v(s.axis - 2) - vt(s.axis - 2);
        }
        continue;
      } else throw std::runtime_error("unknown error kind " + s.kind + " (bias sine noise stance delay)");
      e_[static_cast<std::size_t>(s.axis)] += g * x;
    }
    if (replay_mask != 0 && !replay_.empty()) {
      const double tr = t + replay_shift;
      const auto it = std::lower_bound(replay_.begin(), replay_.end(), tr, [](const auto& r, double v) { return r[0] < v - 1e-9; });
      const auto& r = it == replay_.end() ? replay_.back() : *it;
      for (int i = 0; i < kErrAxes; ++i)
        if (replay_mask & (1u << i)) e_[static_cast<std::size_t>(i)] += g * replay_gain * r[static_cast<std::size_t>(i + 1)];
    }
    return e_;
  }
  const std::array<double, kErrAxes>& current() const { return e_; }

  // out = the true state with this tick's error (sizes kept; t_ns, validity copied).
  void apply(const common::RobotState& truth, const Eigen::Vector3d& pivot_world, common::RobotState& out) const {
    out = truth;
    const Eigen::Matrix3d R = quatRot(truth.q);
    const double yaw = std::atan2(R(1, 0), R(0, 0));
    const Eigen::Matrix3d E = pinocchio::exp3(Eigen::Vector3d(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * Eigen::Vector3d(e_[0], e_[1], 0.0)));
    setQuat(out.q, E * R);
    if (pivot_stance) out.q.head<3>() = pivot_world + E * (truth.q.head<3>() - pivot_world);
    for (int i = 0; i < 6; ++i) out.v(i) += e_[static_cast<std::size_t>(2 + i)];
  }

 private:
  struct Past {
    double t;
    Eigen::Matrix3d tilt;
    Eigen::Matrix<double, 6, 1> v;
  };
  const Past& past(double t) const {
    for (auto it = hist_.rbegin(); it != hist_.rend(); ++it)
      if (it->t <= t + 1e-9) return *it;
    return hist_.front();
  }
  std::array<double, kErrAxes> e_{};
  std::vector<std::array<double, 1 + kErrAxes>> replay_;
  std::deque<Past> hist_;
  std::mt19937 rng_{1};
  std::normal_distribution<double> normal_{0.0, 1.0};
};

// Confidence-weighted centre of the stance soles at configuration q.
inline Eigen::Vector3d stancePivot(const model::RobotModel& robot, pinocchio::Data& d, const Eigen::VectorXd& q, const std::array<double, 2>& w) {
  pinocchio::framesForwardKinematics(robot.model(), d, q);
  const double s = w[0] + w[1];
  const double wl = s > 1e-6 ? w[0] / s : 0.5;
  return wl * d.oMf[robot.soleFrame(model::Side::Left)].translation() + (1.0 - wl) * d.oMf[robot.soleFrame(model::Side::Right)].translation();
}
// `est` with the tilt of `truth` (estimated heading, LOCAL velocity and joints kept), pivoting about the estimated stance soles.
inline void withTrueTilt(const model::RobotModel& robot, pinocchio::Data& d, const common::RobotState& est, const Eigen::VectorXd& qt,
                         const std::array<double, 2>& w, common::RobotState& out) {
  out = est;
  const Eigen::Matrix3d Rt = quatRot(qt), Re = quatRot(est.q);
  const double yt = std::atan2(Rt(1, 0), Rt(0, 0)), ye = std::atan2(Re(1, 0), Re(0, 0));
  const Eigen::Matrix3d R = Eigen::AngleAxisd(ye - yt, Eigen::Vector3d::UnitZ()).toRotationMatrix() * Rt;
  const Eigen::Vector3d pv = stancePivot(robot, d, est.q, w);
  out.q.head<3>() = pv + R * Re.transpose() * (est.q.head<3>() - pv);
  setQuat(out.q, R);
}

}  // namespace hc::apps
