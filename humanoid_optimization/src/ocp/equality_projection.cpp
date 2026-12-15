#include "humanoid_optimization/ocp/equality_projection.hpp"

#include "humanoid_common/worker_pool.hpp"

#include <algorithm>
#include <cmath>

namespace hc::ocp {

namespace {

using Eigen::Map;
using Eigen::MatrixXd;
using Eigen::VectorXd;
using MMap = Map<MatrixXd>;
using VMap = Map<VectorXd>;

enum BoxClass : int { kBoxInactive, kBoxFixing, kBoxPending, kBoxO, kBoxRowJ, kBoxConstant };
enum GenClass : int { kGenInactive, kGenKept, kGenCandidate, kGenSelected, kGenRedundant, kGenStateKept };

}  // namespace

const char* toString(ProjectionStatus status) {
  switch (status) {
    case ProjectionStatus::Ok: return "Ok";
    case ProjectionStatus::Inconsistent: return "Inconsistent";
    case ProjectionStatus::Unsupported: return "Unsupported";
  }
  return "Unknown";
}

struct EqualityProjection::Stage {
  int nx = 0, nu = 0, nbu = 0, nbx = 0, ng = 0, ns = 0, nx_next = 0;
  // ---- classification (per solve) ----
  std::vector<int> bu_class, g_class;  // per full box-u / general row
  std::vector<int> fixed_by;           // per input: the box-u row fixing it, or -1
  std::vector<int> J, O, F;            // free inputs in / outside the equality support; fixed inputs
  std::vector<int> posJ, posO;         // per input: position in J / O, or -1
  std::vector<int> E;                  // candidate general equality rows (columns of the QR)
  std::vector<int> soft_of;            // per full row id [box-u | box-x | general]: soft index or -1
  int nJ = 0, nO = 0, nF = 0, nE = 0, rank = 0;
  VectorXd norms, ehat;                // per candidate: row norm, normalized right-hand side
  // ---- factorization and parametrization u = P u~ + K x + k ----
  MatrixXd M;                          // nu x ng: normalized D_{E,J}^T (zero elsewhere)
  Eigen::ColPivHouseholderQR<MatrixXd> qr;
  MatrixXd Qm;                         // nu x nu: Q of the QR (identity outside the J rows)
  VectorXd qwork;
  MatrixXd W;                          // ng x nx: R11^-T C^_S
  VectorXd w;                          // ng:      R11^-T e^_S
  MatrixXd KJ;                         // nu x nx: top nJ rows used
  VectorXd kJ;                         // nu:      top nJ entries used
  VectorXd kvec;                       // nu: k (kJ on J, fixed values on F, 0 on O)
  // ---- scratch ----
  MatrixXd T1, T2, XJ, Ck, Dk;
  VectorXd t3, g, y;
  // ---- reduced QP storage (capacity) ----
  StageDims rd;
  VectorXd A, B, b, Q, S, R, q, r, C, D, lg, ug, mlg, mug, lbu, ubu, mlbu, mubu, lbx, ubx, mlbx, mubx, Zl, Zu, zl, zu;
  std::vector<int> idxbu, idxbx, idxs;
  std::vector<int> rbu_src, rbx_src, rg_src, rs_src;  // reduced row -> full row (rg_src < 0: box-u row -1-src)
  // ---- reduced solution storage ----
  VectorXd sx, su, spi, slbu, subu, slbx, subx, slg, sug, ssl, ssu, slls, slus;

  void allocate(const StageDims& d, int nx1) {
    nx = d.nx; nu = d.nu; nbu = d.nbu; nbx = d.nbx; ng = d.ng; ns = d.ns; nx_next = nx1;
    const int ngr = ng + nbu;  // reduced general rows: kept general rows + input boxes on J
    bu_class.assign(static_cast<std::size_t>(nbu), kBoxInactive);
    g_class.assign(static_cast<std::size_t>(ng), kGenInactive);
    fixed_by.assign(static_cast<std::size_t>(nu), -1);
    J.assign(static_cast<std::size_t>(nu), 0); O = J; F = J;
    posJ.assign(static_cast<std::size_t>(nu), -1); posO = posJ;
    E.assign(static_cast<std::size_t>(ng), 0);
    soft_of.assign(static_cast<std::size_t>(nbu + nbx + ng), -1);
    norms = VectorXd::Zero(ng); ehat = VectorXd::Zero(ng);
    M = MatrixXd::Zero(nu, ng);
    if (nu > 0 && ng > 0) qr = Eigen::ColPivHouseholderQR<MatrixXd>(nu, ng);
    Qm = MatrixXd::Identity(nu, nu); qwork = VectorXd::Zero(nu);
    W = MatrixXd::Zero(ng, nx); w = VectorXd::Zero(ng);
    KJ = MatrixXd::Zero(nu, nx); kJ = VectorXd::Zero(nu); kvec = VectorXd::Zero(nu);
    T1 = MatrixXd::Zero(nu, nu); T2 = MatrixXd::Zero(nu, nx);
    XJ = MatrixXd::Zero(std::max({nx1, nu, ng, nx}), std::max(nu, nx));
    Ck = MatrixXd::Zero(ng, nx); Dk = MatrixXd::Zero(ng, nu);
    t3 = VectorXd::Zero(nu); g = VectorXd::Zero(nu); y = VectorXd::Zero(std::max(ng, 1));
    A = VectorXd::Zero(nx1 * nx); B = VectorXd::Zero(nx1 * nu); b = VectorXd::Zero(nx1);
    Q = VectorXd::Zero(nx * nx); S = VectorXd::Zero(nu * nx); R = VectorXd::Zero(nu * nu);
    q = VectorXd::Zero(nx); r = VectorXd::Zero(nu);
    C = VectorXd::Zero(ngr * nx); D = VectorXd::Zero(ngr * nu);
    lg = VectorXd::Zero(ngr); ug = lg; mlg = lg; mug = lg;
    lbu = VectorXd::Zero(nbu); ubu = lbu; mlbu = lbu; mubu = lbu;
    lbx = VectorXd::Zero(nbx); ubx = lbx; mlbx = lbx; mubx = lbx;
    Zl = VectorXd::Zero(ns); Zu = Zl; zl = Zl; zu = Zl;
    idxbu.assign(static_cast<std::size_t>(nbu), 0); idxbx.assign(static_cast<std::size_t>(nbx), 0);
    idxs.assign(static_cast<std::size_t>(ns), 0);
    rbu_src = idxbu; rbx_src = idxbx; rg_src.assign(static_cast<std::size_t>(ngr), 0); rs_src = idxs;
    sx = VectorXd::Zero(nx); su = VectorXd::Zero(nu); spi = VectorXd::Zero(nx1);
    slbu = VectorXd::Zero(nbu); subu = slbu; slbx = VectorXd::Zero(nbx); subx = slbx;
    slg = VectorXd::Zero(ngr); sug = slg; ssl = VectorXd::Zero(ns); ssu = ssl; slls = ssl; slus = ssl;
  }

  int nur() const { return nJ - rank + nO; }
  // Columns rank..nJ-1 of Q restricted to the J rows: orthonormal basis of the null space of D^_{S,J}.
  auto Q2() const { return Qm.block(0, rank, nJ, nJ - rank); }
  auto Q1() const { return Qm.topLeftCorner(nJ, rank); }

  // out (m x nur) = X (m x nu) P, with P = [E_J Q2, E_O].
  void timesP(const Eigen::Ref<const MatrixXd>& X, Eigen::Ref<MatrixXd> out) {
    const Eigen::Index m = X.rows();
    const int nj = nJ - rank;
    if (nj > 0) {
      for (int p = 0; p < nJ; ++p) XJ.col(p).head(m) = X.col(J[static_cast<std::size_t>(p)]);
      out.leftCols(nj).noalias() = XJ.topLeftCorner(m, nJ) * Q2();
    }
    for (int p = 0; p < nO; ++p) out.col(nj + p) = X.col(O[static_cast<std::size_t>(p)]);
  }
  // out (nur x m) = P^T Y, Y nu x m (m <= max(nu, nx)).
  void transposePTimes(const Eigen::Ref<const MatrixXd>& Y, Eigen::Ref<MatrixXd> out) {
    const Eigen::Index m = Y.cols();
    const int nj = nJ - rank;
    if (nj > 0) {
      for (int p = 0; p < nJ; ++p) XJ.row(p).head(m) = Y.row(J[static_cast<std::size_t>(p)]);
      out.topRows(nj).noalias() = Q2().transpose() * XJ.topLeftCorner(nJ, m);
    }
    for (int p = 0; p < nO; ++p) out.row(nj + p) = Y.row(O[static_cast<std::size_t>(p)]);
  }
};

EqualityProjection::EqualityProjection(const std::vector<StageDims>& dims) {
  const std::size_t n = dims.size();
  st_.resize(n);
  capacity_ = dims;
  views_.resize(n);
  sol_views_.resize(n);
  stage_info_.resize(n);
  for (std::size_t k = 0; k < n; ++k) {
    const int nx1 = k + 1 < n ? dims[k + 1].nx : 0;
    st_[k].allocate(dims[k], nx1);
    capacity_[k].ng = dims[k].ng + dims[k].nbu;
  }
}

EqualityProjection::~EqualityProjection() = default;

const Eigen::VectorXd& EqualityProjection::x0() const { return st_[0].sx; }

// One stage of the projection (stage-local: reads qp stage k, writes st_[k], views_[k], sol_views_[k]; D-053). The
// returned info holds this stage's counters and, on failure, its status and stage.
ProjectionInfo EqualityProjection::projectStage(int k, const OcpQp& qp, double tau, double tau_red) {
  ProjectionInfo info;
  auto fail = [&](ProjectionStatus status, int kk) {
    info.status = status;
    info.stage = kk;
    return info;
  };
  const int N = static_cast<int>(st_.size()) - 1;
  Stage& s = st_[static_cast<std::size_t>(k)];
  const StageQp& q = qp.stage(k);
  const StageDims& d = qp.dims(k);
  if (d.nx != s.nx || d.nu != s.nu || d.nbu != s.nbu || d.nbx != s.nbx || d.ng != s.ng || d.ns != s.ns)
    return fail(ProjectionStatus::Unsupported, k);
  const int nbu = s.nbu, nbx = s.nbx, ng = s.ng, nu = s.nu, nx = s.nx;

  // ---- soft rows, fixed inputs, candidate equalities ----------------------------------------
  std::fill(s.soft_of.begin(), s.soft_of.end(), -1);
  for (int j = 0; j < s.ns; ++j) s.soft_of[static_cast<std::size_t>(q.idxs[static_cast<std::size_t>(j)])] = j;
  std::fill(s.fixed_by.begin(), s.fixed_by.end(), -1);
  s.kvec.setZero();
  for (int i = 0; i < nbu; ++i) {
    const bool ml = q.mask_lbu(i) != 0.0, mu = q.mask_ubu(i) != 0.0;
    int& cls = s.bu_class[static_cast<std::size_t>(i)];
    if (!ml && !mu) { cls = kBoxInactive; ++info.removed_rows; continue; }
    if (ml && mu && q.lbu(i) == q.ubu(i) && s.soft_of[static_cast<std::size_t>(i)] < 0) {
      const int j = q.idxbu[static_cast<std::size_t>(i)];
      if (s.fixed_by[static_cast<std::size_t>(j)] >= 0) return fail(ProjectionStatus::Unsupported, k);
      s.fixed_by[static_cast<std::size_t>(j)] = i;
      s.kvec(j) = q.lbu(i);
      cls = kBoxFixing;
    } else {
      cls = kBoxPending;
    }
  }
  s.nE = 0;
  for (int i = 0; i < ng; ++i) {
    const bool ml = q.mask_lg(i) != 0.0, mu = q.mask_ug(i) != 0.0;
    int& cls = s.g_class[static_cast<std::size_t>(i)];
    if (!ml && !mu) { cls = kGenInactive; ++info.removed_rows; continue; }
    bool candidate = ml && mu && q.lg(i) == q.ug(i) && s.soft_of[static_cast<std::size_t>(nbu + nbx + i)] < 0;
    if (candidate) {
      bool depends_on_free_input = false;
      for (int j = 0; j < nu && !depends_on_free_input; ++j)
        depends_on_free_input = s.fixed_by[static_cast<std::size_t>(j)] < 0 && q.D(i, j) != 0.0;
      candidate = depends_on_free_input;
    }
    if (candidate) { cls = kGenCandidate; s.E[static_cast<std::size_t>(s.nE++)] = i; }
    else cls = kGenKept;
  }

  // ---- input partition: J (equality support), O (other free inputs), F (fixed) -----------------
  s.nJ = s.nO = s.nF = 0;
  for (int j = 0; j < nu; ++j) {
    s.posJ[static_cast<std::size_t>(j)] = s.posO[static_cast<std::size_t>(j)] = -1;
    if (s.fixed_by[static_cast<std::size_t>(j)] >= 0) { s.F[static_cast<std::size_t>(s.nF++)] = j; continue; }
    bool in_support = false;
    for (int e = 0; e < s.nE && !in_support; ++e) in_support = q.D(s.E[static_cast<std::size_t>(e)], j) != 0.0;
    if (in_support) { s.posJ[static_cast<std::size_t>(j)] = s.nJ; s.J[static_cast<std::size_t>(s.nJ++)] = j; }
    else { s.posO[static_cast<std::size_t>(j)] = s.nO; s.O[static_cast<std::size_t>(s.nO++)] = j; }
  }
  info.fixed_inputs += s.nF;

  // ---- normalized rows, rank-revealing QR, parametrization -------------------------------------
  s.rank = 0;
  if (s.nE > 0) {
    for (int e = 0; e < s.nE; ++e) {
      const int i = s.E[static_cast<std::size_t>(e)];
      double n2 = q.C.row(i).squaredNorm(), rhs = q.lg(i);
      for (int j = 0; j < nu; ++j) {
        if (s.fixed_by[static_cast<std::size_t>(j)] >= 0) rhs -= q.D(i, j) * s.kvec(j);
        else n2 += q.D(i, j) * q.D(i, j);
      }
      s.norms(e) = std::sqrt(n2);
      s.ehat(e) = rhs / s.norms(e);
    }
    s.M.setZero();
    for (int e = 0; e < s.nE; ++e)
      for (int p = 0; p < s.nJ; ++p)
        s.M(p, e) = q.D(s.E[static_cast<std::size_t>(e)], s.J[static_cast<std::size_t>(p)]) / s.norms(e);
    s.qr.compute(s.M);
    const MatrixXd& QR = s.qr.matrixQR();
    const double r00 = std::abs(QR(0, 0));
    const int max_rank = std::min(s.nJ, s.nE);
    while (s.rank < max_rank && std::abs(QR(s.rank, s.rank)) > tau * r00) ++s.rank;
    s.qr.householderQ().setLength(s.rank).evalTo(s.Qm, s.qwork);
    const auto& perm = s.qr.colsPermutation().indices();
    for (int t = 0; t < s.rank; ++t) {
      const int e = perm(t), i = s.E[static_cast<std::size_t>(e)];
      s.W.row(t) = q.C.row(i) / s.norms(e);
      s.w(t) = s.ehat(e);
    }
    // R11^-T applied by forward substitution (R11^T is lower triangular); no inverse is formed.
    const auto R11 = QR.topLeftCorner(s.rank, s.rank).triangularView<Eigen::Upper>();
    R11.transpose().solveInPlace(s.W.topRows(s.rank));
    R11.transpose().solveInPlace(s.w.head(s.rank));
    s.KJ.topRows(s.nJ).noalias() = -s.Q1() * s.W.topRows(s.rank);
    s.kJ.head(s.nJ).noalias() = s.Q1() * s.w.head(s.rank);
    for (int p = 0; p < s.nJ; ++p) s.kvec(s.J[static_cast<std::size_t>(p)]) = s.kJ(p);
    if (s.nJ > 0) info.max_gain = std::max(info.max_gain, s.KJ.topRows(s.nJ).cwiseAbs().maxCoeff());
    info.projected_rows += s.rank;

    // Classify the candidates: selected (independent) or dependent (redundant / state row / error).
    for (int t = 0; t < s.nE; ++t) {
      const int e = perm(t), i = s.E[static_cast<std::size_t>(e)];
      if (t < s.rank) { s.g_class[static_cast<std::size_t>(i)] = kGenSelected; continue; }
      // Reduced unit row: (C^_i + D^_iJ K_J) x + D^_iJ Q2 u~_J = e^_i - D^_iJ k_J.
      const double n = s.norms(e);
      double cu = 0.0, cx = 0.0, cc = s.ehat(e), res0 = 0.0;
      for (int m = 0; m < s.nJ - s.rank; ++m) {
        double v = 0.0;
        for (int p = 0; p < s.nJ; ++p) v += q.D(i, s.J[static_cast<std::size_t>(p)]) * s.Qm(p, s.rank + m);
        cu = std::max(cu, std::abs(v / n));
      }
      for (int c = 0; c < nx; ++c) {
        double v = q.C(i, c);
        for (int p = 0; p < s.nJ; ++p) v += q.D(i, s.J[static_cast<std::size_t>(p)]) * s.KJ(p, c);
        cx = std::max(cx, std::abs(v / n));
        if (k == 0) res0 += v / n * qp.x0()(c);
      }
      for (int p = 0; p < s.nJ; ++p) cc -= q.D(i, s.J[static_cast<std::size_t>(p)]) / n * s.kJ(p);
      // (cx, cu) is the distance of the unit row [C^_i D^_i] from the span of the selected rows: one
      // threshold tau decides numerical dependence, as for the input part (D-012 uses the same rule).
      int cls = kGenStateKept;
      if (cu <= tau) {
        if (k == 0) {  // x_0 is fixed: the row is a constant check
          cls = std::abs(res0 - cc) <= tau_red ? kGenRedundant : -1;
        } else if (cx <= tau) {
          cls = std::abs(cc) <= tau_red ? kGenRedundant : -1;
        }
      }
      if (cls < 0) return fail(ProjectionStatus::Inconsistent, k);
      s.g_class[static_cast<std::size_t>(i)] = cls;
      if (cls == kGenRedundant) ++info.redundant_rows;
      else ++info.state_rows;
    }
  } else {
    s.Qm.setIdentity();
  }

  // ---- reduced rows ------------------------------------------------------------------------
  const int nur = s.nur();
  StageDims& rd = s.rd;
  rd.nx = nx;
  rd.nu = nur;
  rd.nbu = rd.nbx = rd.ng = rd.ns = 0;
  for (int i = 0; i < nbu; ++i) {
    int& cls = s.bu_class[static_cast<std::size_t>(i)];
    if (cls != kBoxPending) continue;
    const int j = q.idxbu[static_cast<std::size_t>(i)];
    if (s.fixed_by[static_cast<std::size_t>(j)] >= 0) {  // inequality on a fixed input: constant
      if (s.soft_of[static_cast<std::size_t>(i)] >= 0) return fail(ProjectionStatus::Unsupported, k);
      const double c = s.kvec(j);
      if ((q.mask_lbu(i) != 0.0 && c < q.lbu(i)) || (q.mask_ubu(i) != 0.0 && c > q.ubu(i)))
        return fail(ProjectionStatus::Inconsistent, k);
      cls = kBoxConstant;
    } else if (s.posO[static_cast<std::size_t>(j)] >= 0) {
      const auto t = static_cast<std::size_t>(rd.nbu);
      s.idxbu[t] = s.nJ - s.rank + s.posO[static_cast<std::size_t>(j)];
      s.lbu(rd.nbu) = q.lbu(i); s.ubu(rd.nbu) = q.ubu(i);
      s.mlbu(rd.nbu) = q.mask_lbu(i); s.mubu(rd.nbu) = q.mask_ubu(i);
      s.rbu_src[t] = i;
      ++rd.nbu;
      cls = kBoxO;
    } else {
      cls = kBoxRowJ;
    }
  }
  for (int i = 0; i < nbx; ++i) {
    if (q.mask_lbx(i) == 0.0 && q.mask_ubx(i) == 0.0) { ++info.removed_rows; continue; }
    const auto t = static_cast<std::size_t>(rd.nbx);
    s.idxbx[t] = q.idxbx[static_cast<std::size_t>(i)];
    s.lbx(rd.nbx) = q.lbx(i); s.ubx(rd.nbx) = q.ubx(i);
    s.mlbx(rd.nbx) = q.mask_lbx(i); s.mubx(rd.nbx) = q.mask_ubx(i);
    s.rbx_src[t] = i;
    ++rd.nbx;
  }
  // General rows of the reduced QP: kept general rows (incl. state rows), then input boxes on J.
  int m1 = 0;
  for (int i = 0; i < ng; ++i) {
    const int cls = s.g_class[static_cast<std::size_t>(i)];
    if (cls != kGenKept && cls != kGenStateKept) continue;
    s.Ck.row(m1) = q.C.row(i);
    s.Dk.row(m1) = q.D.row(i);
    s.rg_src[static_cast<std::size_t>(m1)] = i;
    ++m1;
  }
  int m2 = 0;
  for (int i = 0; i < nbu; ++i)
    if (s.bu_class[static_cast<std::size_t>(i)] == kBoxRowJ) s.rg_src[static_cast<std::size_t>(m1 + m2++)] = -1 - i;
  rd.ng = m1 + m2;
  MMap Cr(s.C.data(), rd.ng, nx), Dr(s.D.data(), rd.ng, nur);
  if (m1 > 0) {
    // C~ = C + D K (only the J columns of D contribute), D~ = D P, bounds - D k.
    Cr.topRows(m1) = s.Ck.topRows(m1);
    bool dj_zero = true;
    for (int p = 0; p < s.nJ && dj_zero; ++p) dj_zero = s.Dk.col(s.J[static_cast<std::size_t>(p)]).head(m1).isZero(0.0);
    if (!dj_zero) {
      for (int p = 0; p < s.nJ; ++p) s.XJ.col(p).head(m1) = s.Dk.col(s.J[static_cast<std::size_t>(p)]).head(m1);
      Cr.topRows(m1).noalias() += s.XJ.topLeftCorner(m1, s.nJ) * s.KJ.topRows(s.nJ);
    }
    if (nur > 0) s.timesP(s.Dk.topRows(m1), Dr.topRows(m1));
    for (int t = 0; t < m1; ++t) {
      const int i = s.rg_src[static_cast<std::size_t>(t)];
      const double shift = s.Dk.row(t).dot(s.kvec);
      s.lg(t) = q.lg(i) - shift; s.ug(t) = q.ug(i) - shift;
      s.mlg(t) = q.mask_lg(i); s.mug(t) = q.mask_ug(i);
    }
  }
  for (int t = m1; t < rd.ng; ++t) {  // u_j = Q2(p,:) u~_J + K_J(p,:) x + k_J(p), j = J[p]
    const int i = -1 - s.rg_src[static_cast<std::size_t>(t)];
    const int p = s.posJ[static_cast<std::size_t>(q.idxbu[static_cast<std::size_t>(i)])];
    Cr.row(t) = s.KJ.row(p);
    Dr.row(t).setZero();
    Dr.row(t).head(s.nJ - s.rank) = s.Qm.row(p).segment(s.rank, s.nJ - s.rank);
    s.lg(t) = q.lbu(i) - s.kJ(p); s.ug(t) = q.ubu(i) - s.kJ(p);
    s.mlg(t) = q.mask_lbu(i); s.mug(t) = q.mask_ubu(i);
  }
  // Soft rows in the reduced numbering [box-u | box-x | general].
  auto addSoft = [&](int full_row, int reduced_row) {
    const int j = s.soft_of[static_cast<std::size_t>(full_row)];
    if (j < 0) return;
    const auto t = static_cast<std::size_t>(rd.ns);
    s.idxs[t] = reduced_row;
    s.Zl(rd.ns) = q.Zl(j); s.Zu(rd.ns) = q.Zu(j); s.zl(rd.ns) = q.zl(j); s.zu(rd.ns) = q.zu(j);
    s.rs_src[t] = j;
    ++rd.ns;
  };
  for (int t = 0; t < rd.nbu; ++t) addSoft(s.rbu_src[static_cast<std::size_t>(t)], t);
  for (int t = 0; t < rd.nbx; ++t) addSoft(nbu + s.rbx_src[static_cast<std::size_t>(t)], rd.nbu + t);
  for (int t = 0; t < rd.ng; ++t) {
    const int src = s.rg_src[static_cast<std::size_t>(t)];
    addSoft(src >= 0 ? nbu + nbx + src : -1 - src, rd.nbu + rd.nbx + t);
  }

  // ---- cost and dynamics -------------------------------------------------------------------
  MMap Qr(s.Q.data(), nx, nx), Sr(s.S.data(), nur, nx), Rr(s.R.data(), nur, nur);
  VMap qr_(s.q.data(), nx), rr(s.r.data(), nur);
  Qr = q.Q;
  qr_ = q.q;
  if (nu > 0) {
    // T2 = R K + S (nu x nx), t3 = R k + r.
    s.T2 = q.S;
    if (s.nJ > 0) {
      for (int p = 0; p < s.nJ; ++p) s.XJ.col(p).head(nu) = q.R.col(s.J[static_cast<std::size_t>(p)]);
      s.T2.noalias() += s.XJ.topLeftCorner(nu, s.nJ) * s.KJ.topRows(s.nJ);
    }
    s.t3 = q.r;
    s.t3.noalias() += q.R * s.kvec;
    if (nur > 0) {
      s.timesP(q.R, s.T1.leftCols(nur));            // R P
      s.transposePTimes(s.T1.leftCols(nur), Rr);   // P^T R P
      s.transposePTimes(s.T2, Sr);                  // P^T (R K + S)
      s.transposePTimes(s.t3, rr);                  // P^T (R k + r)
    }
    // Q~ = Q + K^T (R K + S) + S^T K = Q + K_J^T T2_J + S_J^T K_J (K is zero outside J); symmetrized.
    if (s.nJ > 0) {
      for (int p = 0; p < s.nJ; ++p) s.XJ.row(p).head(nx) = s.T2.row(s.J[static_cast<std::size_t>(p)]);
      Qr.noalias() += s.KJ.topRows(s.nJ).transpose() * s.XJ.topLeftCorner(s.nJ, nx);
      for (int p = 0; p < s.nJ; ++p) s.XJ.row(p).head(nx) = q.S.row(s.J[static_cast<std::size_t>(p)]);
      Qr.noalias() += s.XJ.topLeftCorner(s.nJ, nx).transpose() * s.KJ.topRows(s.nJ);
      for (int p = 0; p < s.nJ; ++p) qr_.noalias() += s.KJ.row(p).transpose() * s.t3(s.J[static_cast<std::size_t>(p)]);
    }
    qr_.noalias() += q.S.transpose() * s.kvec;
    for (int i = 0; i < nx; ++i)
      for (int j = 0; j < i; ++j) Qr(i, j) = Qr(j, i) = 0.5 * (Qr(i, j) + Qr(j, i));
  }
  if (k < N) {
    MMap Ar(s.A.data(), s.nx_next, nx), Br(s.B.data(), s.nx_next, nur);
    VMap br(s.b.data(), s.nx_next);
    Ar = q.A;
    br = q.b;
    if (nu > 0) {
      if (s.nJ > 0) {
        for (int p = 0; p < s.nJ; ++p) s.XJ.col(p).head(s.nx_next) = q.B.col(s.J[static_cast<std::size_t>(p)]);
        Ar.noalias() += s.XJ.topLeftCorner(s.nx_next, s.nJ) * s.KJ.topRows(s.nJ);
      }
      br.noalias() += q.B * s.kvec;
      if (nur > 0) s.timesP(q.B, Br);
    }
  }
  info.reduced_nu += nur;

  // ---- views -------------------------------------------------------------------------------
  StageView& v = views_[static_cast<std::size_t>(k)];
  v.dims = rd;
  v.nx_next = s.nx_next;
  v.A = s.A.data(); v.B = s.B.data(); v.b = s.b.data();
  v.Q = s.Q.data(); v.S = s.S.data(); v.R = s.R.data(); v.q = s.q.data(); v.r = s.r.data();
  v.idxbu = s.idxbu.data(); v.idxbx = s.idxbx.data();
  v.lbu = s.lbu.data(); v.ubu = s.ubu.data(); v.mask_lbu = s.mlbu.data(); v.mask_ubu = s.mubu.data();
  v.lbx = s.lbx.data(); v.ubx = s.ubx.data(); v.mask_lbx = s.mlbx.data(); v.mask_ubx = s.mubx.data();
  v.C = s.C.data(); v.D = s.D.data(); v.lg = s.lg.data(); v.ug = s.ug.data();
  v.mask_lg = s.mlg.data(); v.mask_ug = s.mug.data();
  v.idxs = s.idxs.data(); v.Zl = s.Zl.data(); v.Zu = s.Zu.data(); v.zl = s.zl.data(); v.zu = s.zu.data();
  SolutionView& o = sol_views_[static_cast<std::size_t>(k)];
  o.x = s.sx.data(); o.u = s.su.data(); o.pi = s.spi.data();
  o.lam_lbu = s.slbu.data(); o.lam_ubu = s.subu.data(); o.lam_lbx = s.slbx.data(); o.lam_ubx = s.subx.data();
  o.lam_lg = s.slg.data(); o.lam_ug = s.sug.data();
  o.sl = s.ssl.data(); o.su = s.ssu.data(); o.lam_ls = s.slls.data(); o.lam_us = s.slus.data();
  return info;
}

ProjectionInfo EqualityProjection::project(const OcpQp& qp, const ProjectionSettings& settings) {
  ProjectionInfo info;
  const int N = static_cast<int>(st_.size()) - 1;
  if (qp.horizon() != N) {
    info.status = ProjectionStatus::Unsupported;
    info.stage = -1;
    return info;
  }
  const double tau = settings.rank_tol, tau_red = settings.redundancy_tol;
  st_[0].sx = qp.x0();
  auto body = [&](int k) { stage_info_[static_cast<std::size_t>(k)] = projectStage(k, qp, tau, tau_red); };
  if (pool_ != nullptr) pool_->run(N + 1, body);
  else
    for (int k = 0; k <= N; ++k) body(k);
  // In stage order: the counters of the stages up to the first failure, which is reported (as the serial loop did).
  for (int k = 0; k <= N; ++k) {
    const ProjectionInfo& si = stage_info_[static_cast<std::size_t>(k)];
    info.fixed_inputs += si.fixed_inputs;
    info.projected_rows += si.projected_rows;
    info.redundant_rows += si.redundant_rows;
    info.state_rows += si.state_rows;
    info.removed_rows += si.removed_rows;
    info.reduced_nu += si.reduced_nu;
    info.max_gain = std::max(info.max_gain, si.max_gain);
    if (si.status != ProjectionStatus::Ok) {
      info.status = si.status;
      info.stage = si.stage;
      return info;
    }
  }
  return info;
}

void EqualityProjection::setWarmStart(const OcpQp& qp, const OcpQpSolution& full) {
  for (std::size_t k = 0; k < st_.size(); ++k) {
    Stage& s = st_[k];
    const VectorXd& x = k == 0 ? qp.x0() : full.x[k];
    if (k > 0) s.sx = x;
    const int nj = s.nJ - s.rank;
    if (nj > 0) {  // u~_J = Q2^T (u_J - K_J x - k_J)
      auto tmp = s.g.head(s.nJ);
      tmp.noalias() = -s.KJ.topRows(s.nJ) * x;
      for (int p = 0; p < s.nJ; ++p) tmp(p) += full.u[k](s.J[static_cast<std::size_t>(p)]) - s.kJ(p);
      s.su.head(nj).noalias() = s.Q2().transpose() * tmp;
    }
    for (int p = 0; p < s.nO; ++p) s.su(nj + p) = full.u[k](s.O[static_cast<std::size_t>(p)]);
    for (int t = 0; t < s.rd.ns; ++t) {
      const int j = s.rs_src[static_cast<std::size_t>(t)];
      s.ssl(t) = full.sl[k](j);
      s.ssu(t) = full.su[k](j);
    }
  }
}

// Inverse of the multiplier part of recoverStage(): the kept rows' multipliers and the dynamics multipliers.
void EqualityProjection::setDualWarmStart(const OcpQpSolution& full) {
  const std::size_t n = st_.size();
  for (std::size_t k = 0; k < n; ++k) {
    Stage& s = st_[k];
    if (k + 1 < n) s.spi = full.pi[k];
    for (int t = 0; t < s.rd.nbu; ++t) {
      const int i = s.rbu_src[static_cast<std::size_t>(t)];
      s.slbu(t) = full.lam_lbu[k](i);
      s.subu(t) = full.lam_ubu[k](i);
    }
    for (int t = 0; t < s.rd.nbx; ++t) {
      const int i = s.rbx_src[static_cast<std::size_t>(t)];
      s.slbx(t) = full.lam_lbx[k](i);
      s.subx(t) = full.lam_ubx[k](i);
    }
    for (int t = 0; t < s.rd.ng; ++t) {
      const int src = s.rg_src[static_cast<std::size_t>(t)];
      s.slg(t) = src >= 0 ? full.lam_lg[k](src) : full.lam_lbu[k](-1 - src);
      s.sug(t) = src >= 0 ? full.lam_ug[k](src) : full.lam_ubu[k](-1 - src);
    }
    for (int t = 0; t < s.rd.ns; ++t) {
      const int j = s.rs_src[static_cast<std::size_t>(t)];
      s.slls(t) = full.lam_ls[k](j);
      s.slus(t) = full.lam_us[k](j);
    }
  }
}

void EqualityProjection::recover(const OcpQp& qp, OcpQpSolution& full) {
  auto body = [&](int kk) { recoverStage(static_cast<std::size_t>(kk), qp, full); };
  if (pool_ != nullptr) pool_->run(static_cast<int>(st_.size()), body);
  else
    for (std::size_t k = 0; k < st_.size(); ++k) body(static_cast<int>(k));
}

// Stage k of recover(): writes full.*[k] only (D-053).
void EqualityProjection::recoverStage(std::size_t k, const OcpQp& qp, OcpQpSolution& full) {
  const std::size_t n = st_.size();
  {
    Stage& s = st_[k];
    const StageQp& q = qp.stage(static_cast<int>(k));
    const int nj = s.nJ - s.rank;
    // ---- primal ----
    if (k == 0) full.x[0] = qp.x0();
    else full.x[k] = s.sx;
    const VectorXd& x = full.x[k];
    VectorXd& u = full.u[k];
    if (s.nu > 0) {
      for (int p = 0; p < s.nO; ++p) u(s.O[static_cast<std::size_t>(p)]) = s.su(nj + p);
      for (int p = 0; p < s.nF; ++p) u(s.F[static_cast<std::size_t>(p)]) = s.kvec(s.F[static_cast<std::size_t>(p)]);
      if (s.nJ > 0) {
        auto uj = s.g.head(s.nJ);
        uj.noalias() = s.KJ.topRows(s.nJ) * x;
        if (nj > 0) uj.noalias() += s.Q2() * s.su.head(nj);
        for (int p = 0; p < s.nJ; ++p) u(s.J[static_cast<std::size_t>(p)]) = uj(p) + s.kJ(p);
      }
    }
    if (k + 1 < n) full.pi[k] = s.spi;
    // ---- multipliers of kept rows and soft slacks ----
    full.lam_lbu[k].setZero(); full.lam_ubu[k].setZero();
    full.lam_lbx[k].setZero(); full.lam_ubx[k].setZero();
    full.lam_lg[k].setZero(); full.lam_ug[k].setZero();
    // Soft rows removed with their (inactive) row: the slack is decoupled, so its optimum is s = 0 with
    // slack-bound multiplier lam_s = z (slack stationarity Z s + z - lam_s = 0). Mapped rows overwrite.
    full.sl[k].setZero(); full.su[k].setZero();
    full.lam_ls[k] = q.zl; full.lam_us[k] = q.zu;
    for (int t = 0; t < s.rd.nbu; ++t) {
      const int i = s.rbu_src[static_cast<std::size_t>(t)];
      full.lam_lbu[k](i) = s.slbu(t); full.lam_ubu[k](i) = s.subu(t);
    }
    for (int t = 0; t < s.rd.nbx; ++t) {
      const int i = s.rbx_src[static_cast<std::size_t>(t)];
      full.lam_lbx[k](i) = s.slbx(t); full.lam_ubx[k](i) = s.subx(t);
    }
    for (int t = 0; t < s.rd.ng; ++t) {
      const int src = s.rg_src[static_cast<std::size_t>(t)];
      if (src >= 0) { full.lam_lg[k](src) = s.slg(t); full.lam_ug[k](src) = s.sug(t); }
      else { full.lam_lbu[k](-1 - src) = s.slg(t); full.lam_ubu[k](-1 - src) = s.sug(t); }
    }
    for (int t = 0; t < s.rd.ns; ++t) {
      const int j = s.rs_src[static_cast<std::size_t>(t)];
      full.sl[k](j) = s.ssl(t); full.su[k](j) = s.ssu(t);
      full.lam_ls[k](j) = s.slls(t); full.lam_us[k](j) = s.slus(t);
    }
    // ---- multipliers of eliminated equalities (MATHEMATICS.md §6, recovery) ----
    if (s.nu == 0 || (s.rank == 0 && s.nF == 0)) return;
    // g = full u-stationarity without the eliminated rows (their multipliers are still zero here).
    VectorXd& g = s.g;
    g = q.r;
    g.noalias() += q.R * u;
    g.noalias() += q.S * x;
    if (k + 1 < n) g.noalias() += q.B.transpose() * full.pi[k];
    for (int i = 0; i < s.nbu; ++i)
      g(q.idxbu[static_cast<std::size_t>(i)]) += q.mask_ubu(i) * full.lam_ubu[k](i) - q.mask_lbu(i) * full.lam_lbu[k](i);
    for (int i = 0; i < s.ng; ++i) {
      const double net = q.mask_ug(i) * full.lam_ug[k](i) - q.mask_lg(i) * full.lam_lg[k](i);
      if (net != 0.0) g.noalias() += q.D.row(i).transpose() * net;
    }
    if (s.rank > 0) {
      // R11 nu^ = -Q1^T g_J (back substitution), nu_i = nu^_i / n_i.
      auto yr = s.y.head(s.rank);
      for (int t = 0; t < s.rank; ++t) {
        double v = 0.0;
        for (int p = 0; p < s.nJ; ++p) v += s.Qm(p, t) * g(s.J[static_cast<std::size_t>(p)]);
        yr(t) = -v;
      }
      s.qr.matrixQR().topLeftCorner(s.rank, s.rank).triangularView<Eigen::Upper>().solveInPlace(yr);
      const auto& perm = s.qr.colsPermutation().indices();
      for (int t = 0; t < s.rank; ++t) {
        const int e = perm(t), i = s.E[static_cast<std::size_t>(e)];
        const double nu_i = yr(t) / s.norms(e);
        full.lam_ug[k](i) = std::max(nu_i, 0.0);
        full.lam_lg[k](i) = std::max(-nu_i, 0.0);
        g.noalias() += q.D.row(i).transpose() * nu_i;
      }
    }
    for (int p = 0; p < s.nF; ++p) {  // fixed inputs: (lam_ub - lam_lb) = -g_j
      const int j = s.F[static_cast<std::size_t>(p)], i = s.fixed_by[static_cast<std::size_t>(j)];
      full.lam_ubu[k](i) = std::max(-g(j), 0.0);
      full.lam_lbu[k](i) = std::max(g(j), 0.0);
    }
  }
}

}  // namespace hc::ocp
