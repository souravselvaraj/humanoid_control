// Test problem: an ocp::OcpQp viewed as a NonlinearOcp (Euclidean states, linear dynamics, quadratic
// cost, linear constraints). On such a problem one Gauss-Newton SQP step with alpha = 1 is the exact
// QP solution, which tests the SQP linearization against the QP layer.
#pragma once

#include "ocp/nonlinear_ocp.hpp"
#include "ocp/ocp_qp.hpp"

#include <vector>

namespace hc::test {

class LinearOcp final : public ocp::NonlinearOcp {
 public:
  explicit LinearOcp(const ocp::OcpQp& qp) : qp_(qp) {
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
    }
  }
  int horizon() const override { return qp_.horizon(); }
  const ocp::NlpStageStructure& structure(int k) const override { return structure_[static_cast<std::size_t>(k)]; }
  void integrate(int, const Eigen::VectorXd& x, const Eigen::VectorXd& dx, Eigen::VectorXd& out) const override { out = x + dx; }
  void difference(int, const Eigen::VectorXd& x0, const Eigen::VectorXd& x1, Eigen::VectorXd& dx) const override { dx = x1 - x0; }
  void differenceJacobian(int, const Eigen::VectorXd&, const Eigen::VectorXd&, Eigen::MatrixXd& J) const override { J.setIdentity(); }
  void evaluate(int k, const Eigen::VectorXd& x, const Eigen::VectorXd& u, bool derivatives, ocp::StageEvaluation& e) const override {
    const auto& s = qp_.stage(k);
    if (k < qp_.horizon()) {
      e.f.noalias() = s.A * x;
      e.f.noalias() += s.B * u;
      e.f += s.b;
    }
    e.cost = 0.5 * x.dot(s.Q * x) + u.dot(s.S * x) + 0.5 * u.dot(s.R * u) + s.q.dot(x) + s.r.dot(u);
    for (std::size_t i = 0; i < s.idxbx.size(); ++i) e.xb(static_cast<Eigen::Index>(i)) = x(s.idxbx[i]);
    e.lbx = s.lbx; e.ubx = s.ubx; e.lbu = s.lbu; e.ubu = s.ubu;
    e.g.noalias() = s.C * x;
    e.g.noalias() += s.D * u;
    e.lg = s.lg; e.ug = s.ug;
    e.mask_lbu = s.mask_lbu; e.mask_ubu = s.mask_ubu; e.mask_lbx = s.mask_lbx; e.mask_ubx = s.mask_ubx;
    e.mask_lg = s.mask_lg; e.mask_ug = s.mask_ug;
    if (!derivatives) return;
    if (k < qp_.horizon()) { e.Fx = s.A; e.Fu = s.B; }
    e.gx.noalias() = s.Q * x;
    e.gx.noalias() += s.S.transpose() * u;
    e.gx += s.q;
    e.gu.noalias() = s.R * u;
    e.gu.noalias() += s.S * x;
    e.gu += s.r;
    e.Hxx = s.Q; e.Huu = s.R; e.Hux = s.S;
    e.Gx = s.C; e.Gu = s.D;
  }

 private:
  const ocp::OcpQp& qp_;
  std::vector<ocp::NlpStageStructure> structure_;
};

}  // namespace hc::test
