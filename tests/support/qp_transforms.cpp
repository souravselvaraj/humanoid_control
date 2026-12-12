#include "support/qp_transforms.hpp"

#include <Eigen/QR>

#include <stdexcept>

namespace hc::test {

using Eigen::MatrixXd;
using Eigen::VectorXd;

namespace {

struct Row {  // one constraint row of stage k in [box-u | box-x | general] order
  enum Kind { BoxU, BoxX, General } kind;
  int index;  // index within its kind
  double lb, ub, mlb, mub;
  bool active() const { return mlb != 0.0 || mub != 0.0; }
  bool equality() const { return mlb != 0.0 && mub != 0.0 && lb == ub; }
};

std::vector<Row> rowsOf(const ocp::OcpQp& qp, int k) {
  const auto& s = qp.stage(k);
  const auto& d = qp.dims(k);
  std::vector<Row> rows;
  for (int i = 0; i < d.nbu; ++i) rows.push_back({Row::BoxU, i, s.lbu(i), s.ubu(i), s.mask_lbu(i), s.mask_ubu(i)});
  for (int i = 0; i < d.nbx; ++i) rows.push_back({Row::BoxX, i, s.lbx(i), s.ubx(i), s.mask_lbx(i), s.mask_ubx(i)});
  for (int i = 0; i < d.ng; ++i) rows.push_back({Row::General, i, s.lg(i), s.ug(i), s.mask_lg(i), s.mask_ug(i)});
  return rows;
}

}  // namespace

ocp::OcpQp stripRows(const ocp::OcpQp& qp, const StripOptions& o) {
  const int N = qp.horizon();
  std::vector<ocp::StageDims> dims(static_cast<std::size_t>(N + 1));
  std::vector<std::vector<Row>> keep(static_cast<std::size_t>(N + 1));
  for (int k = 0; k <= N; ++k) {
    if (qp.dims(k).ns != 0) throw std::invalid_argument("stripRows: soft rows not supported");
    auto& d = dims[static_cast<std::size_t>(k)];
    d.nx = qp.dims(k).nx;
    d.nu = qp.dims(k).nu;
    for (const Row& r : rowsOf(qp, k)) {
      if (!r.active()) continue;
      if (r.equality() ? !o.keep_equalities : !o.keep_inequalities) continue;
      keep[static_cast<std::size_t>(k)].push_back(r);
      (r.kind == Row::BoxU ? d.nbu : r.kind == Row::BoxX ? d.nbx : d.ng)++;
    }
  }
  ocp::OcpQp out(dims);
  out.x0() = qp.x0();
  for (int k = 0; k <= N; ++k) {
    const auto& s = qp.stage(k);
    auto& t = out.stage(k);
    t.A = s.A; t.B = s.B; t.b = s.b; t.Q = s.Q; t.S = s.S; t.R = s.R; t.q = s.q; t.r = s.r;
    int ibu = 0, ibx = 0, ig = 0;
    for (const Row& r : keep[static_cast<std::size_t>(k)]) {
      if (r.kind == Row::BoxU) {
        t.idxbu[static_cast<std::size_t>(ibu)] = s.idxbu[static_cast<std::size_t>(r.index)];
        t.lbu(ibu) = r.lb; t.ubu(ibu) = r.ub; t.mask_lbu(ibu) = r.mlb; t.mask_ubu(ibu) = r.mub; ++ibu;
      } else if (r.kind == Row::BoxX) {
        t.idxbx[static_cast<std::size_t>(ibx)] = s.idxbx[static_cast<std::size_t>(r.index)];
        t.lbx(ibx) = r.lb; t.ubx(ibx) = r.ub; t.mask_lbx(ibx) = r.mlb; t.mask_ubx(ibx) = r.mub; ++ibx;
      } else {
        t.C.row(ig) = s.C.row(r.index); t.D.row(ig) = s.D.row(r.index);
        t.lg(ig) = r.lb; t.ug(ig) = r.ub; t.mask_lg(ig) = r.mlb; t.mask_ug(ig) = r.mub; ++ig;
      }
    }
  }
  return out;
}

ProjectedQp projectEqualities(const ocp::OcpQp& qp) {
  const int N = qp.horizon();
  std::vector<ocp::StageDims> dims(static_cast<std::size_t>(N + 1));
  ProjectedQp out{ocp::OcpQp({{1, 0}, {1, 0}}), {}, {}, {}};
  out.P.resize(static_cast<std::size_t>(N + 1));
  out.K.resize(static_cast<std::size_t>(N + 1));
  out.k.resize(static_cast<std::size_t>(N + 1));
  std::vector<std::vector<Row>> ineq(static_cast<std::size_t>(N + 1));

  for (int k = 0; k <= N; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    const auto& s = qp.stage(k);
    const int nx = qp.dims(k).nx, nu = qp.dims(k).nu;
    if (qp.dims(k).ns != 0) throw std::invalid_argument("projectEqualities: soft rows not supported");
    // Equality rows E: C_e x + D_e u = e (box-u equalities have C_e = 0, D_e = unit row).
    std::vector<Row> eq;
    for (const Row& r : rowsOf(qp, k)) {
      if (!r.active()) continue;
      if (r.equality() && r.kind != Row::BoxX && nu > 0) eq.push_back(r);
      else ineq[ks].push_back(r);
    }
    const int ne = static_cast<int>(eq.size());
    if (ne > nu) throw std::invalid_argument("projectEqualities: more equalities than inputs");
    MatrixXd Ce = MatrixXd::Zero(ne, nx), De = MatrixXd::Zero(ne, nu);
    VectorXd e(ne);
    for (int i = 0; i < ne; ++i) {
      const Row& r = eq[static_cast<std::size_t>(i)];
      if (r.kind == Row::BoxU) De(i, s.idxbu[static_cast<std::size_t>(r.index)]) = 1.0;
      else { Ce.row(i) = s.C.row(r.index); De.row(i) = s.D.row(r.index); }
      e(i) = r.lb;
    }
    MatrixXd P = MatrixXd::Identity(nu, nu), K = MatrixXd::Zero(nu, nx);
    VectorXd kv = VectorXd::Zero(nu);
    if (ne > 0) {
      const Eigen::HouseholderQR<MatrixXd> qr(De.transpose());  // De^T = Q [R; 0]
      const MatrixXd Q = qr.householderQ() * MatrixXd::Identity(nu, nu);
      const auto R = qr.matrixQR().topLeftCorner(ne, ne).triangularView<Eigen::Upper>();
      const MatrixXd Q1 = Q.leftCols(ne);
      P = Q.rightCols(nu - ne);
      // y = R^-T (e - C_e x): triangular solves, no explicit inverse.
      const MatrixXd RinvT_Ce = R.transpose().solve(Ce);
      const VectorXd RinvT_e = R.transpose().solve(e);
      K = -Q1 * RinvT_Ce;
      kv = Q1 * RinvT_e;
    }
    out.P[ks] = P; out.K[ks] = K; out.k[ks] = kv;
    auto& d = dims[ks];
    d.nx = nx;
    d.nu = nu - ne;
    for (const Row& r : ineq[ks]) (r.kind == Row::BoxX ? d.nbx : d.ng)++;  // box-u rows become general rows
  }

  out.qp = ocp::OcpQp(dims);
  out.qp.x0() = qp.x0();
  for (int k = 0; k <= N; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    const auto& s = qp.stage(k);
    auto& t = out.qp.stage(k);
    const MatrixXd& P = out.P[ks];
    const MatrixXd& K = out.K[ks];
    const VectorXd& kv = out.k[ks];
    if (k < N) {
      t.A = s.A + s.B * K;
      t.B = s.B * P;
      t.b = s.b + s.B * kv;
    }
    const VectorXd rk = s.r + s.R * kv;
    t.R = P.transpose() * s.R * P;
    t.S = P.transpose() * (s.R * K + s.S);
    t.Q = s.Q + K.transpose() * s.R * K + K.transpose() * s.S + s.S.transpose() * K;
    t.r = P.transpose() * rk;
    t.q = s.q + K.transpose() * rk + s.S.transpose() * kv;
    int ibx = 0, ig = 0;
    for (const Row& r : ineq[ks]) {
      if (r.kind == Row::BoxX) {
        t.idxbx[static_cast<std::size_t>(ibx)] = s.idxbx[static_cast<std::size_t>(r.index)];
        t.lbx(ibx) = r.lb; t.ubx(ibx) = r.ub; t.mask_lbx(ibx) = r.mlb; t.mask_ubx(ibx) = r.mub; ++ibx;
        continue;
      }
      Eigen::RowVectorXd cx, du;
      double shift;
      if (r.kind == Row::BoxU) {
        const int iu = s.idxbu[static_cast<std::size_t>(r.index)];
        cx = K.row(iu); du = P.row(iu); shift = kv(iu);
      } else {
        cx = s.C.row(r.index) + s.D.row(r.index) * K;
        du = s.D.row(r.index) * P;
        shift = s.D.row(r.index).dot(kv);
      }
      t.C.row(ig) = cx; t.D.row(ig) = du;
      t.lg(ig) = r.lb - shift; t.ug(ig) = r.ub - shift; t.mask_lg(ig) = r.mlb; t.mask_ug(ig) = r.mub;
      ++ig;
    }
  }
  return out;
}

void recoverPrimal(const ProjectedQp& p, const ocp::OcpQpSolution& reduced, ocp::OcpQpSolution& full) {
  for (std::size_t k = 0; k < full.x.size(); ++k) {
    full.x[k] = reduced.x[k];
    if (full.u[k].size() > 0) full.u[k] = p.P[k] * reduced.u[k] + p.K[k] * reduced.x[k] + p.k[k];
  }
}

}  // namespace hc::test
