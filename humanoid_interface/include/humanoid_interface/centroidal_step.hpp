// One-stage integrators of the kinematic-centroidal dynamics with held inputs, values and derivatives (D-066;
// MATHEMATICS §10a). State storage x = (hbar = h_G / m (6), q (30)), tangent (35); input u = (f_L, tau_L, f_R, tau_R, v_j).
//
//   Euler     hbar_1 = hbar_0 + T hbar_dot_0, q_1 = q_0 (+) T v_0 (the OCP's default; computed by the OCP itself)
//   Midpoint  the same vector field once more at x_0 (+) (T/2) f(x_0, u)
//   Analytic  CoM, linear and angular momentum, joints and base position in closed form; the base rotation by one Euler step
//   Hybrid    the same closed forms; the base rotation by the Lie-group midpoint rule
// The closed form of the angular momentum takes the loaded soles as standing still during the stage.
#pragma once

#include "humanoid_model/robot_model.hpp"

#include <pinocchio/multibody/data.hpp>

#include <Eigen/Core>

#include <string>

namespace hc::mpc {

enum class Integrator { Euler, Midpoint, Analytic, Hybrid };
const char* toString(Integrator i);
Integrator integratorFromString(const std::string& s);  // euler | midpoint | analytic | hybrid

// Quantities at the stage's start that the OCP has already computed (world axes; Jacobians on the LOCAL tangent of q).
struct StageStart {
  Eigen::Vector3d com, sole[2];
  Eigen::Matrix3d R;                   // base rotation
  const Eigen::VectorXd* v = nullptr;  // generalized velocity (29), base LOCAL
  // Derivatives (only read when derivatives are requested):
  const Eigen::MatrixXd *dv_dh = nullptr, *dv_dq = nullptr, *dv_dvj = nullptr;  // 29x6, 29x29, 29x23
  const Eigen::MatrixXd *Jcom = nullptr, *Jsole[2] = {nullptr, nullptr};        // 3x29; 6x29 (rows 0-2 linear, world axes)
};

class CentroidalStep {
 public:
  CentroidalStep(const model::RobotModel& robot, double dt);
  // x_1 = Phi(x, u) for Midpoint, Analytic and Hybrid; with derivatives, Fx (35 x 35) and Fu (35 x 35) map tangents at (x, u)
  // to the tangent at x_1. One object per stage and thread. Analytic and Hybrid are allocation-free once constructed;
  // Midpoint (kept for comparison) is not.
  void step(Integrator method, const StageStart& s, const Eigen::VectorXd& x, const Eigen::VectorXd& u, Eigen::VectorXd& x1, bool derivatives,
            Eigen::MatrixXd* Fx, Eigen::MatrixXd* Fu);
  // The angular part of hbar after time t of the stage in closed form (tests).
  static Eigen::Vector3d angularMomentum(double t, double mass, const StageStart& s, const Eigen::VectorXd& x, const Eigen::VectorXd& u);

 private:
  void structured(bool midpoint, const StageStart& s, const Eigen::VectorXd& x, const Eigen::VectorXd& u, Eigen::VectorXd& x1, bool derivatives,
                  Eigen::MatrixXd* Fx, Eigen::MatrixXd* Fu);
  void fullMidpoint(const StageStart& s, const Eigen::VectorXd& x, const Eigen::VectorXd& u, Eigen::VectorXd& x1, bool derivatives, Eigen::MatrixXd* Fx,
                    Eigen::MatrixXd* Fu);
  // d ell(t) / d(x, u) for the closed form (rows 3 x 35 each).
  void angularMomentumDerivative(double t, const StageStart& s, const Eigen::VectorXd& x, const Eigen::VectorXd& u);

  const model::RobotModel& robot_;
  double dt_, mass_;
  pinocchio::Data data_, data_end_;
  Eigen::VectorXd qb_, q1_, vb_, a0_, v_, dv_, xm_;
  Eigen::MatrixXd dh_dq_, dhdot_dq_, dhdot_dv_, dhdot_da_;
  Eigen::Matrix<double, 3, 35> dlx_, dlu_, dw0x_, dw0u_, dthx_, dthu_, dwx_, dwu_, dt1x_, dt1u_, dpx_, dpu_;
  Eigen::Matrix<double, 3, 23> H_, D_, Jr1_;
  Eigen::MatrixXd Jsole_[2], Jcom_, dvx_, dvu_, dxmx_, dxmu_, D0_, D1_, Mx_, Mu_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> solve_;
};

}  // namespace hc::mpc
