// Independent high-accuracy integration of the kinematic-centroidal dynamics with held inputs (D-066; validation only).
//
// Deliberately shares nothing with the OCP's formulas beyond Pinocchio itself: an adaptive Dormand-Prince 5(4) method on the
// plain ODE y = (v_c, L/m, p, quaternion (x, y, z, w), q_j), with the base velocity from the joint-space mass matrix (the
// momentum about the base origin, M_bb v_b + M_bj v_j) instead of the centroidal map, and the quaternion's own rate.
#pragma once

#include "humanoid_model/robot_model.hpp"

#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/multibody/data.hpp>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace hc::mpc {

class ReferenceIntegrator {
 public:
  using State = Eigen::Matrix<double, 36, 1>;
  // What "the wrench is held over the stage" means when the sole moves (MATHEMATICS §10a, "When the closed form is exact"):
  //   Fixed     - constant about the world point where the sole reference point was at the start (the sole standing still, or
  //               rolling about its centre of pressure under a constant ground reaction);
  //   Kinematic - constant in world axes about the sole reference point as the kinematics move it;
  //   Body      - constant in the sole's own axes about its reference point (force and torque turn with the foot).
  enum class FootPoint { Kinematic, Fixed, Body };

  explicit ReferenceIntegrator(const model::RobotModel& robot, double tolerance = 1e-12) : robot_(robot), data_(robot.model()), tol_(tolerance) {
    q_ = Eigen::VectorXd::Zero(robot.model().nq);
  }

  // x: the OCP's state storage (hbar, p, quat (x, y, z, w), q_j); returns the state after time T.
  State integrate(const Eigen::VectorXd& x, const Eigen::VectorXd& u, double T, FootPoint mode) {
    State y = x;
    soles(y, sole0_);
    for (int i = 0; i < 2; ++i) R0_[static_cast<std::size_t>(i)] = data_.oMf[robot_.soleFrame(static_cast<model::Side>(i))].rotation();
    mode_ = mode;
    static constexpr double c[7] = {0, 1. / 5, 3. / 10, 4. / 5, 8. / 9, 1, 1};
    (void)c;  // autonomous system
    static constexpr double A[7][6] = {{},
                                       {1. / 5},
                                       {3. / 40, 9. / 40},
                                       {44. / 45, -56. / 15, 32. / 9},
                                       {19372. / 6561, -25360. / 2187, 64448. / 6561, -212. / 729},
                                       {9017. / 3168, -355. / 33, 46732. / 5247, 49. / 176, -5103. / 18656},
                                       {35. / 384, 0, 500. / 1113, 125. / 192, -2187. / 6784, 11. / 84}};
    static constexpr double e[7] = {71. / 57600, 0, -71. / 16695, 71. / 1920, -17253. / 339200, 22. / 525, -1. / 40};
    std::array<State, 7> k;
    double t = 0.0, h = T / 8.0;
    k[0] = rhs(y, u);
    for (int steps = 0; t < T; ++steps) {
      if (steps > 20000) throw std::runtime_error("ReferenceIntegrator: no convergence");
      h = std::min(h, T - t);
      State yn = y;
      for (int s = 1; s < 7; ++s) {
        yn = y;
        for (int j = 0; j < s; ++j) yn += h * A[s][j] * k[static_cast<std::size_t>(j)];
        k[static_cast<std::size_t>(s)] = rhs(yn, u);
      }
      State err = State::Zero();
      for (int s = 0; s < 7; ++s) err += h * e[s] * k[static_cast<std::size_t>(s)];
      const double r = err.lpNorm<Eigen::Infinity>() / tol_;
      if (r <= 1.0) {
        t += h;
        y = yn;  // first same as last
        y.segment<4>(9).normalize();
        k[0] = rhs(y, u);
      }
      h *= std::clamp(0.9 * std::pow(std::max(r, 1e-10), -0.2), 0.2, 5.0);
    }
    return y;
  }

 private:
  void configuration(const State& y) {
    q_ = y.tail<30>();
    q_.segment<4>(3).normalize();
  }
  void soles(const State& y, std::array<Eigen::Vector3d, 2>& p) {
    configuration(y);
    pinocchio::framesForwardKinematics(robot_.model(), data_, q_);
    for (int i = 0; i < 2; ++i) p[static_cast<std::size_t>(i)] = data_.oMf[robot_.soleFrame(static_cast<model::Side>(i))].translation();
  }
  State rhs(const State& y, const Eigen::VectorXd& u) {
    const double m = robot_.mass();
    const Eigen::Vector3d g(0, 0, -9.81);
    std::array<Eigen::Vector3d, 2> p = sole0_;
    std::array<Eigen::Matrix3d, 2> turn{{Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity()}};
    if (mode_ != FootPoint::Fixed) soles(y, p);
    if (mode_ == FootPoint::Body)
      for (std::size_t i = 0; i < 2; ++i) turn[i] = data_.oMf[robot_.soleFrame(static_cast<model::Side>(i))].rotation() * R0_[i].transpose();
    configuration(y);
    const Eigen::Matrix3d R = Eigen::Quaterniond(q_(6), q_(3), q_(4), q_(5)).toRotationMatrix();
    pinocchio::crba(robot_.model(), data_, q_);
    const Eigen::Matrix<double, 6, 6> Mbb = data_.M.topLeftCorner<6, 6>().selfadjointView<Eigen::Upper>();
    const Eigen::Matrix3d mrx = -Mbb.topRightCorner<3, 3>();  // M_bb = [m I, -m [r]x; m [r]x, I_b]
    const Eigen::Vector3d r(mrx(2, 1) / m, mrx(0, 2) / m, mrx(1, 0) / m);
    const Eigen::Vector3d com = q_.head<3>() + R * r;
    Eigen::Matrix<double, 6, 1> h;  // momentum in base axes about the base origin
    h.head<3>() = R.transpose() * (m * y.head<3>());
    h.tail<3>() = R.transpose() * (m * y.segment<3>(3)) + r.cross(Eigen::Vector3d(h.head<3>()));
    h.noalias() -= data_.M.topRightCorner(6, 23) * u.tail<23>();
    const Eigen::Matrix<double, 6, 1> vb = Mbb.llt().solve(h);
    State d;
    Eigen::Vector3d f = Eigen::Vector3d::Zero(), n = Eigen::Vector3d::Zero();
    for (int i = 0; i < 2; ++i) {
      const Eigen::Matrix3d& Q = turn[static_cast<std::size_t>(i)];
      const Eigen::Vector3d fi = Q * u.segment<3>(6 * i);
      f += fi;
      n += (p[static_cast<std::size_t>(i)] - com).cross(fi) + Q * u.segment<3>(6 * i + 3);
    }
    d.head<3>() = g + f / m;
    d.segment<3>(3) = n / m;
    d.segment<3>(6) = R * vb.head<3>();
    const Eigen::Vector3d w = vb.tail<3>(), v = q_.segment<3>(3);  // quaternion (v, s): q_dot = 1/2 q * (w, 0)
    const double s = q_(6);
    d.segment<3>(9) = 0.5 * (s * w + v.cross(w));
    d(12) = -0.5 * v.dot(w);
    d.tail<23>() = u.tail<23>();
    return d;
  }

  const model::RobotModel& robot_;
  pinocchio::Data data_;
  double tol_;
  FootPoint mode_ = FootPoint::Kinematic;
  std::array<Eigen::Vector3d, 2> sole0_;
  std::array<Eigen::Matrix3d, 2> R0_;
  Eigen::VectorXd q_;
};

}  // namespace hc::mpc
