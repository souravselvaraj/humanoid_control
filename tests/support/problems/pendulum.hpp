// Test problem: torque-limited pendulum, RK4 discretization with exact chain-rule Jacobians.
//   theta_ddot = -(g/l) sin(theta) - c theta_dot + d u,  c = b/(m l^2), d = 1/(m l^2)
// State x = [theta, omega] (Euclidean), input u = torque.
// Constraints: |u| <= u_max (box), |omega| <= omega_max (box, stages >= 1), "wall"
// l sin(theta) >= -wall * l (nonlinear general row, lower side only, stages >= 1), optional terminal
// equality x_N = x_ref (two general rows, lb == ub), optional passive window u = 0 (box lb == ub),
// optional NaN injection (failure-path tests).
#pragma once

#include "humanoid_optimization/ocp/nonlinear_ocp.hpp"

#include <Eigen/Dense>

#include <cmath>
#include <limits>
#include <vector>

namespace hc::test {

struct PendulumOptions {
  int N = 60;
  double dt = 0.05;
  double m = 1.0, l = 1.0, b = 0.1, g = 9.81;
  double u_max = 2.0;        // < m g l: swing-up requires pumping
  double omega_max = 8.0;
  double wall = 0.9;         // l sin(theta) >= -wall * l
  double theta_ref = M_PI;
  double w_theta = 1.0, w_omega = 0.1, w_u = 0.01, w_terminal = 100.0;
  bool terminal_equality = false;
  int passive_begin = -1, passive_end = -1;  // u = 0 on stages [begin, end)
  int nan_stage = -1;                         // inject NaN into the cost at this stage
  // Relax the state constraints (omega box and wall row, stages >= 1) with exact-L1 slacks
  // (penalty soft_weight per unit violation), as planned for MPC state constraints.
  bool soft_state_constraints = false;
  double soft_weight = 1e3;
};

class Pendulum final : public ocp::NonlinearOcp {
 public:
  explicit Pendulum(PendulumOptions o) : o_(o) {
    for (int k = 0; k <= o_.N; ++k) {
      ocp::NlpStageStructure s;
      s.nxq = s.ndx = 2;
      s.nu = k < o_.N ? 1 : 0;
      if (k < o_.N) s.idxbu = {0};
      if (k > 0) s.idxbx = {1};
      s.ng = (k > 0 ? 1 : 0) + (k == o_.N && o_.terminal_equality ? 2 : 0);
      if (o_.soft_state_constraints && k > 0) {
        // Row indices in [box-u | box-x | general]: omega box and wall row.
        const int nbu = static_cast<int>(s.idxbu.size());
        s.idxs = {nbu, nbu + 1};
        s.zl = s.zu = Eigen::Vector2d::Constant(o_.soft_weight);
        s.Zl = s.Zu = Eigen::Vector2d::Constant(1e-6);
      }
      structure_.push_back(s);
    }
  }

  const PendulumOptions& options() const { return o_; }
  int horizon() const override { return o_.N; }
  const ocp::NlpStageStructure& structure(int k) const override { return structure_[static_cast<std::size_t>(k)]; }
  void integrate(int, const Eigen::VectorXd& x, const Eigen::VectorXd& dx, Eigen::VectorXd& out) const override { out = x + dx; }
  void difference(int, const Eigen::VectorXd& x0, const Eigen::VectorXd& x1, Eigen::VectorXd& dx) const override { dx = x1 - x0; }
  void differenceJacobian(int, const Eigen::VectorXd&, const Eigen::VectorXd&, Eigen::MatrixXd& J) const override { J.setIdentity(); }

  // Continuous dynamics and Jacobian.
  Eigen::Vector2d f(const Eigen::Vector2d& x, double u) const {
    return {x(1), -(o_.g / o_.l) * std::sin(x(0)) - c() * x(1) + d() * u};
  }
  Eigen::Matrix2d fx(const Eigen::Vector2d& x) const {
    Eigen::Matrix2d J;
    J << 0.0, 1.0, -(o_.g / o_.l) * std::cos(x(0)), -c();
    return J;
  }
  // One RK4 step of length h with Jacobians (chain rule through the four stages).
  Eigen::Vector2d rk4(const Eigen::Vector2d& x, double u, double h, Eigen::Matrix2d* Fx = nullptr, Eigen::Vector2d* Fu = nullptr) const {
    const Eigen::Vector2d fu(0.0, d());
    const Eigen::Matrix2d I = Eigen::Matrix2d::Identity();
    const Eigen::Vector2d k1 = f(x, u);
    const Eigen::Vector2d x2 = x + 0.5 * h * k1;
    const Eigen::Vector2d k2 = f(x2, u);
    const Eigen::Vector2d x3 = x + 0.5 * h * k2;
    const Eigen::Vector2d k3 = f(x3, u);
    const Eigen::Vector2d x4 = x + h * k3;
    const Eigen::Vector2d k4 = f(x4, u);
    if (Fx != nullptr) {
      const Eigen::Matrix2d K1 = fx(x);
      const Eigen::Matrix2d K2 = fx(x2) * (I + 0.5 * h * K1);
      const Eigen::Matrix2d K3 = fx(x3) * (I + 0.5 * h * K2);
      const Eigen::Matrix2d K4 = fx(x4) * (I + h * K3);
      *Fx = I + (h / 6.0) * (K1 + 2.0 * K2 + 2.0 * K3 + K4);
      const Eigen::Vector2d U1 = fu;
      const Eigen::Vector2d U2 = fx(x2) * (0.5 * h * U1) + fu;
      const Eigen::Vector2d U3 = fx(x3) * (0.5 * h * U2) + fu;
      const Eigen::Vector2d U4 = fx(x4) * (h * U3) + fu;
      *Fu = (h / 6.0) * (U1 + 2.0 * U2 + 2.0 * U3 + U4);
    }
    return x + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
  }

  void evaluate(int k, const Eigen::VectorXd& xv, const Eigen::VectorXd& uv, bool derivatives, ocp::StageEvaluation& e) const override {
    const Eigen::Vector2d x(xv(0), xv(1));
    const bool terminal = k == o_.N;
    const double u = terminal ? 0.0 : uv(0);
    if (!terminal) {
      Eigen::Matrix2d Fx;
      Eigen::Vector2d Fu;
      e.f = rk4(x, u, o_.dt, derivatives ? &Fx : nullptr, derivatives ? &Fu : nullptr);
      if (derivatives) { e.Fx = Fx; e.Fu = Fu; }
    }
    // Cost: 1/2 [w_th (th - ref)^2 + w_om om^2 + w_u u^2]; terminal: 1/2 w_T [(th - ref)^2 + om^2].
    const double eth = x(0) - o_.theta_ref;
    const double wth = terminal ? o_.w_terminal : o_.w_theta;
    const double wom = terminal ? o_.w_terminal : o_.w_omega;
    e.cost = 0.5 * (wth * eth * eth + wom * x(1) * x(1) + (terminal ? 0.0 : o_.w_u * u * u));
    if (k == o_.nan_stage) e.cost = std::numeric_limits<double>::quiet_NaN();
    if (!terminal) {
      const bool passive = k >= o_.passive_begin && k < o_.passive_end;
      e.lbu(0) = passive ? 0.0 : -o_.u_max;
      e.ubu(0) = passive ? 0.0 : o_.u_max;
    }
    int row = 0;
    if (k > 0) {
      e.xb(0) = x(1);
      e.lbx(0) = -o_.omega_max;
      e.ubx(0) = o_.omega_max;
      e.g(0) = o_.l * std::sin(x(0));
      e.lg(0) = -o_.wall * o_.l;
      e.ug(0) = 0.0;          // inactive side (masked): any finite value
      e.mask_ug(0) = 0.0;
      row = 1;
    }
    if (terminal && o_.terminal_equality) {
      e.g(row) = x(0); e.lg(row) = e.ug(row) = o_.theta_ref;
      e.g(row + 1) = x(1); e.lg(row + 1) = e.ug(row + 1) = 0.0;
    }
    if (!derivatives) return;
    e.gx << wth * eth, wom * x(1);
    e.Hxx.setZero();
    e.Hxx(0, 0) = wth;
    e.Hxx(1, 1) = wom;
    if (!terminal) {
      e.gu(0) = o_.w_u * u;
      e.Huu(0, 0) = o_.w_u;
      e.Hux.setZero();
    }
    e.Gx.setZero();
    if (k > 0) e.Gx(0, 0) = o_.l * std::cos(x(0));
    if (terminal && o_.terminal_equality) { e.Gx(row, 0) = 1.0; e.Gx(row + 1, 1) = 1.0; }
  }

 private:
  double c() const { return o_.b / (o_.m * o_.l * o_.l); }
  double d() const { return 1.0 / (o_.m * o_.l * o_.l); }
  PendulumOptions o_;
  std::vector<ocp::NlpStageStructure> structure_;
};

}  // namespace hc::test
