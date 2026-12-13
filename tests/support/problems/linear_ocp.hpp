// Test problem: an ocp::OcpQp viewed as a NonlinearOcp (Euclidean states, quadratic cost, linear
// constraints) with optional nonlinear dynamics
//   f(x, u) = A x + B u + b + gamma * tanh(M x),   Fx = A + gamma * diag(1 - tanh^2(M x)) M,
// M supplied by the caller. gamma = 0: a QP, where one Gauss-Newton SQP step with
// alpha = 1 is the exact QP solution (tests the SQP linearization against the QP layer). gamma > 0:
// a humanoid-sized nonlinear problem with the same constraint structure (M1 performance study).
// evaluate() is allocation-free (preallocated scratch).
#pragma once

#include "humanoid_optimization/ocp/nonlinear_ocp.hpp"
#include "humanoid_optimization/ocp/ocp_qp.hpp"

#include <cmath>
#include <vector>

namespace hc::test {

class LinearOcp final : public ocp::NonlinearOcp {
 public:
  // gamma = 0: QP. gamma > 0: nonlinear dynamics with the given matrices M (e.g. from makeRandomOcp,
  // whose constraints are built around the trajectory of these same nonlinear dynamics).
  explicit LinearOcp(const ocp::OcpQp& qp, double gamma = 0.0, std::vector<Eigen::MatrixXd> M = {})
      : qp_(qp), gamma_(gamma) {
    for (int k = 0; k <= qp.horizon(); ++k) {
      const auto& d = qp.dims(k);
      const auto& s = qp.stage(k);
      ocp::NlpStageStructure st;
      st.nxq = st.ndx = d.nx;
      st.nu = d.nu;
      st.idxbu = s.idxbu;
      st.idxbx = s.idxbx;
      st.ng = d.ng;
      st.idxs = s.idxs; st.Zl = s.Zl; st.Zu = s.Zu; st.zl = s.zl; st.zu = s.zu;
      structure_.push_back(st);
      M_.push_back(static_cast<std::size_t>(k) < M.size() ? M[static_cast<std::size_t>(k)] : Eigen::MatrixXd::Zero(d.nx, d.nx));
      qx_.push_back(Eigen::VectorXd::Zero(d.nx));
      ru_.push_back(Eigen::VectorXd::Zero(d.nu));
      sx_.push_back(Eigen::VectorXd::Zero(d.nu));
    }
  }
  int horizon() const override { return qp_.horizon(); }
  const ocp::NlpStageStructure& structure(int k) const override { return structure_[static_cast<std::size_t>(k)]; }
  void integrate(int, const Eigen::VectorXd& x, const Eigen::VectorXd& dx, Eigen::VectorXd& out) const override { out = x + dx; }
  void difference(int, const Eigen::VectorXd& x0, const Eigen::VectorXd& x1, Eigen::VectorXd& dx) const override { dx = x1 - x0; }
  void differenceJacobian(int, const Eigen::VectorXd&, const Eigen::VectorXd&, Eigen::MatrixXd& J) const override { J.setIdentity(); }

  void evaluate(int k, const Eigen::VectorXd& x, const Eigen::VectorXd& u, bool derivatives, ocp::StageEvaluation& e) const override {
    const auto ks = static_cast<std::size_t>(k);
    const auto& s = qp_.stage(k);
    const Eigen::MatrixXd& M = M_[ks];
    if (k < qp_.horizon()) {
      e.f.noalias() = s.A * x;
      e.f.noalias() += s.B * u;
      e.f += s.b;
      if (gamma_ != 0.0)
        for (Eigen::Index i = 0; i < e.f.size(); ++i) e.f(i) += gamma_ * std::tanh(M.row(i).dot(x));
    }
    // Cost 1/2 x'Qx + u'Sx + 1/2 u'Ru + q'x + r'u via preallocated products.
    Eigen::VectorXd& qx = qx_[ks];
    Eigen::VectorXd& ru = ru_[ks];
    Eigen::VectorXd& sx = sx_[ks];
    qx.noalias() = s.Q * x;
    ru.noalias() = s.R * u;
    sx.noalias() = s.S * x;
    e.cost = 0.5 * x.dot(qx) + u.dot(sx) + 0.5 * u.dot(ru) + s.q.dot(x) + s.r.dot(u);
    for (std::size_t i = 0; i < s.idxbx.size(); ++i) e.xb(static_cast<Eigen::Index>(i)) = x(s.idxbx[i]);
    e.lbx = s.lbx; e.ubx = s.ubx; e.lbu = s.lbu; e.ubu = s.ubu;
    e.g.noalias() = s.C * x;
    e.g.noalias() += s.D * u;
    e.lg = s.lg; e.ug = s.ug;
    e.mask_lbu = s.mask_lbu; e.mask_ubu = s.mask_ubu; e.mask_lbx = s.mask_lbx; e.mask_ubx = s.mask_ubx;
    e.mask_lg = s.mask_lg; e.mask_ug = s.mask_ug;
    if (!derivatives) return;
    if (k < qp_.horizon()) {
      e.Fx = s.A;
      if (gamma_ != 0.0)
        for (Eigen::Index i = 0; i < e.Fx.rows(); ++i) {
          const double t = std::tanh(M.row(i).dot(x));
          e.Fx.row(i) += gamma_ * (1.0 - t * t) * M.row(i);
        }
      e.Fu = s.B;
    }
    e.gx = qx;
    e.gx.noalias() += s.S.transpose() * u;
    e.gx += s.q;
    e.gu = ru;
    e.gu += sx;
    e.gu += s.r;
    e.Hxx = s.Q; e.Huu = s.R; e.Hux = s.S;
    e.Gx = s.C; e.Gu = s.D;
  }

 private:
  const ocp::OcpQp& qp_;
  double gamma_;
  std::vector<ocp::NlpStageStructure> structure_;
  std::vector<Eigen::MatrixXd> M_;
  mutable std::vector<Eigen::VectorXd> qx_, ru_, sx_;  // scratch (not thread-safe)
};

}  // namespace hc::test
