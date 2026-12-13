// Test problem: rigid-body attitude control on SO(3) x R^3 (manifold multiple shooting).
// Storage x = [q (x, y, z, w; Eigen coefficient order), omega (body frame)] (7); tangent
// dx = [d_theta (right/local perturbation R Exp(d_theta)), d_omega] (6); input tau (body torque, 3).
// Dynamics (explicit Euler on the manifold):
//   R+ = R Exp(h omega),   omega+ = omega + h J^-1 (tau - omega x J omega)
// Tangent Jacobians (MATHEMATICS.md §4 convention F(x (+) dx) = F (+) (Fx dx)):
//   dR+/dtheta = Exp(h omega)^T,  dR+/domega = h Jr(h omega),
//   domega+/domega = I - h J^-1 ([omega]x J - [J omega]x),  domega+/dtau = h J^-1.
// Cost: 1/2 w_R |Log(R_ref^T R)|^2 + 1/2 w_w |omega|^2 + 1/2 w_t |tau|^2 (GN: e = Log(R_ref^T R),
// de/dtheta = Jr^-1(e)). Boxes: |tau_i| <= tau_max; |omega_i| <= omega_max (stages >= 1).
#pragma once

#include "humanoid_optimization/ocp/nonlinear_ocp.hpp"
#include "support/so3.hpp"

#include <vector>

namespace hc::test {

struct AttitudeOptions {
  int N = 40;
  double dt = 0.05;
  Eigen::Vector3d inertia{0.05, 0.08, 0.10};  // principal inertia (kg m^2)
  double tau_max = 0.15;
  double omega_max = 2.0;
  double w_R = 10.0, w_omega = 0.5, w_tau = 1.0, w_terminal = 100.0;
  Eigen::Quaterniond q_ref = Eigen::Quaterniond(Eigen::AngleAxisd(2.0 * M_PI / 3.0, Eigen::Vector3d(1, 1, 0).normalized()));
};

class Attitude final : public ocp::NonlinearOcp {
 public:
  explicit Attitude(AttitudeOptions o) : o_(o) {
    for (int k = 0; k <= o_.N; ++k) {
      ocp::NlpStageStructure s;
      s.nxq = 7;
      s.ndx = 6;
      s.nu = k < o_.N ? 3 : 0;
      if (k < o_.N) s.idxbu = {0, 1, 2};
      if (k > 0) s.idxbx = {3, 4, 5};  // omega: Euclidean tangent coordinates
      structure_.push_back(s);
    }
  }
  int horizon() const override { return o_.N; }
  const ocp::NlpStageStructure& structure(int k) const override { return structure_[static_cast<std::size_t>(k)]; }

  static Eigen::Matrix3d rotation(const Eigen::VectorXd& x) {
    return Eigen::Quaterniond(x(3), x(0), x(1), x(2)).normalized().toRotationMatrix();
  }
  static void setRotation(const Eigen::Matrix3d& R, Eigen::VectorXd& x) {
    const Eigen::Quaterniond q(R);
    x.head<4>() = q.coeffs();  // (x, y, z, w)
  }

  void integrate(int, const Eigen::VectorXd& x, const Eigen::VectorXd& dx, Eigen::VectorXd& out) const override {
    setRotation(rotation(x) * so3::Exp(dx.head<3>()), out);
    out.tail<3>() = x.tail<3>() + dx.tail<3>();
  }
  void difference(int, const Eigen::VectorXd& x0, const Eigen::VectorXd& x1, Eigen::VectorXd& dx) const override {
    dx.head<3>() = so3::Log(rotation(x0).transpose() * rotation(x1));
    dx.tail<3>() = x1.tail<3>() - x0.tail<3>();
  }
  void differenceJacobian(int, const Eigen::VectorXd& x0, const Eigen::VectorXd& x1, Eigen::MatrixXd& J) const override {
    J.setZero();
    J.topLeftCorner<3, 3>() = so3::JrInv(so3::Log(rotation(x0).transpose() * rotation(x1)));
    J.bottomRightCorner<3, 3>().setIdentity();
  }

  void evaluate(int k, const Eigen::VectorXd& x, const Eigen::VectorXd& u, bool derivatives, ocp::StageEvaluation& e) const override {
    const bool terminal = k == o_.N;
    const Eigen::Matrix3d R = rotation(x);
    const Eigen::Vector3d w = x.tail<3>();
    const Eigen::Matrix3d J = o_.inertia.asDiagonal();
    const Eigen::Matrix3d Jinv = o_.inertia.cwiseInverse().asDiagonal();
    const double h = o_.dt;
    if (!terminal) {
      const Eigen::Vector3d tau = u.head<3>();
      setRotation(R * so3::Exp(h * w), e.f);
      e.f.tail<3>() = w + h * Jinv * (tau - w.cross(J * w));
      if (derivatives) {
        e.Fx.setZero();
        e.Fx.topLeftCorner<3, 3>() = so3::Exp(h * w).transpose();
        e.Fx.topRightCorner<3, 3>() = h * so3::Jr(h * w);
        e.Fx.bottomRightCorner<3, 3>() = Eigen::Matrix3d::Identity() - h * Jinv * (so3::hat(w) * J - so3::hat(J * w));
        e.Fu.setZero();
        e.Fu.bottomRows<3>() = h * Jinv;
      }
    }
    const Eigen::Vector3d err = so3::Log(o_.q_ref.toRotationMatrix().transpose() * R);
    const double wR = terminal ? o_.w_terminal : o_.w_R;
    const double ww = terminal ? o_.w_terminal : o_.w_omega;
    e.cost = 0.5 * wR * err.squaredNorm() + 0.5 * ww * w.squaredNorm() + (terminal ? 0.0 : 0.5 * o_.w_tau * u.head<3>().squaredNorm());
    if (!terminal) { e.lbu.setConstant(-o_.tau_max); e.ubu.setConstant(o_.tau_max); }
    if (k > 0) { e.xb = w; e.lbx.setConstant(-o_.omega_max); e.ubx.setConstant(o_.omega_max); }
    if (!derivatives) return;
    const Eigen::Matrix3d Je = so3::JrInv(err);  // d err / d theta
    e.gx.head<3>() = wR * Je.transpose() * err;
    e.gx.tail<3>() = ww * w;
    e.Hxx.setZero();
    e.Hxx.topLeftCorner<3, 3>() = wR * Je.transpose() * Je;
    e.Hxx.bottomRightCorner<3, 3>() = ww * Eigen::Matrix3d::Identity();
    if (!terminal) {
      e.gu = o_.w_tau * u;
      e.Huu = o_.w_tau * Eigen::Matrix3d::Identity();
      e.Hux.setZero();
    }
  }

 private:
  AttitudeOptions o_;
  std::vector<ocp::NlpStageStructure> structure_;
};

}  // namespace hc::test
