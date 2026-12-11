#include "support/dense_qp.hpp"

#include <stdexcept>

namespace hc::test {

DenseQp toDense(const ocp::OcpQp& qp) {
  DenseQp d;
  const int N = qp.horizon();
  int off = 0;
  for (int k = 0; k <= N; ++k) {
    d.x_offset.push_back(off);
    off += qp.dims(k).nx;
    d.u_offset.push_back(off);
    off += qp.dims(k).nu;
  }
  d.nz = off;
  d.H = Eigen::MatrixXd::Zero(d.nz, d.nz);
  d.g = Eigen::VectorXd::Zero(d.nz);

  std::vector<Eigen::RowVectorXd> eq_rows, in_rows;
  std::vector<double> eq_rhs, in_l, in_u;
  constexpr double kInf = 1e20;
  auto row_on = [&](int k) { (void)k; return Eigen::RowVectorXd::Zero(d.nz); };

  // x0 = x0()
  for (int i = 0; i < qp.dims(0).nx; ++i) {
    Eigen::RowVectorXd r = row_on(0);
    r(d.x_offset[0] + i) = 1.0;
    eq_rows.push_back(r);
    eq_rhs.push_back(qp.x0()(i));
  }
  for (int k = 0; k <= N; ++k) {
    const auto& s = qp.stage(k);
    const auto& dk = qp.dims(k);
    if (dk.ns != 0) throw std::invalid_argument("toDense: soft constraints not supported");
    const int xo = d.x_offset[static_cast<std::size_t>(k)], uo = d.u_offset[static_cast<std::size_t>(k)];
    d.H.block(xo, xo, dk.nx, dk.nx) = s.Q;
    d.H.block(uo, uo, dk.nu, dk.nu) = s.R;
    d.H.block(uo, xo, dk.nu, dk.nx) = s.S;
    d.H.block(xo, uo, dk.nx, dk.nu) = s.S.transpose();
    d.g.segment(xo, dk.nx) = s.q;
    d.g.segment(uo, dk.nu) = s.r;
    if (k < N) {
      const int xn = d.x_offset[static_cast<std::size_t>(k + 1)];
      for (int i = 0; i < s.A.rows(); ++i) {
        Eigen::RowVectorXd r = row_on(k);
        r.segment(xo, dk.nx) = s.A.row(i);
        r.segment(uo, dk.nu) = s.B.row(i);
        r(xn + i) = -1.0;
        eq_rows.push_back(r);
        eq_rhs.push_back(-s.b(i));
      }
    }
    auto add = [&](const Eigen::RowVectorXd& r, double lb, double ub, double mlb, double mub) {
      if (mlb == 0.0 && mub == 0.0) return;
      if (mlb != 0.0 && mub != 0.0 && lb == ub) { eq_rows.push_back(r); eq_rhs.push_back(lb); return; }
      in_rows.push_back(r);
      in_l.push_back(mlb != 0.0 ? lb : -kInf);
      in_u.push_back(mub != 0.0 ? ub : kInf);
    };
    for (int i = 0; i < dk.nbu; ++i) {
      Eigen::RowVectorXd r = row_on(k);
      r(uo + s.idxbu[static_cast<std::size_t>(i)]) = 1.0;
      add(r, s.lbu(i), s.ubu(i), s.mask_lbu(i), s.mask_ubu(i));
    }
    for (int i = 0; i < dk.nbx; ++i) {
      Eigen::RowVectorXd r = row_on(k);
      r(xo + s.idxbx[static_cast<std::size_t>(i)]) = 1.0;
      add(r, s.lbx(i), s.ubx(i), s.mask_lbx(i), s.mask_ubx(i));
    }
    for (int i = 0; i < dk.ng; ++i) {
      Eigen::RowVectorXd r = row_on(k);
      r.segment(xo, dk.nx) = s.C.row(i);
      r.segment(uo, dk.nu) = s.D.row(i);
      add(r, s.lg(i), s.ug(i), s.mask_lg(i), s.mask_ug(i));
    }
  }
  d.A.resize(static_cast<Eigen::Index>(eq_rows.size()), d.nz);
  d.b.resize(static_cast<Eigen::Index>(eq_rows.size()));
  for (std::size_t i = 0; i < eq_rows.size(); ++i) { d.A.row(static_cast<Eigen::Index>(i)) = eq_rows[i]; d.b(static_cast<Eigen::Index>(i)) = eq_rhs[i]; }
  d.C.resize(static_cast<Eigen::Index>(in_rows.size()), d.nz);
  d.l.resize(static_cast<Eigen::Index>(in_rows.size()));
  d.u.resize(static_cast<Eigen::Index>(in_rows.size()));
  for (std::size_t i = 0; i < in_rows.size(); ++i) {
    const auto ii = static_cast<Eigen::Index>(i);
    d.C.row(ii) = in_rows[i]; d.l(ii) = in_l[i]; d.u(ii) = in_u[i];
  }
  return d;
}

void fromDense(const DenseQp& dense, const Eigen::VectorXd& z, ocp::OcpQpSolution& sol) {
  for (std::size_t k = 0; k < sol.x.size(); ++k) {
    sol.x[k] = z.segment(dense.x_offset[k], sol.x[k].size());
    sol.u[k] = z.segment(dense.u_offset[k], sol.u[k].size());
  }
}

double denseObjective(const DenseQp& dense, const Eigen::VectorXd& z) { return 0.5 * z.dot(dense.H * z) + dense.g.dot(z); }

}  // namespace hc::test
