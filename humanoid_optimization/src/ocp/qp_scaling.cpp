#include "humanoid_optimization/ocp/qp_scaling.hpp"

#include <algorithm>
#include <cmath>

namespace hc::ocp {

namespace {

using Eigen::VectorXd;

double colInf(const Eigen::MatrixXd& m, int j) { return m.rows() > 0 ? m.col(j).cwiseAbs().maxCoeff() : 0.0; }
double rowInf(const Eigen::MatrixXd& m, int i) { return m.cols() > 0 ? m.row(i).cwiseAbs().maxCoeff() : 0.0; }
bool active(const VectorXd& ml, const VectorXd& mu, int i) { return ml(i) != 0.0 || mu(i) != 0.0; }

}  // namespace

QpScaling::QpScaling(const std::vector<StageDims>& dims) : scaled_(dims) {
  for (std::size_t k = 0; k < dims.size(); ++k) {
    const StageDims& d = dims[k];
    du_.push_back(VectorXd::Ones(d.nu)); dx_.push_back(VectorXd::Ones(d.nx)); eg_.push_back(VectorXd::Ones(d.ng));
    rho_.push_back(VectorXd::Ones(d.ns));
    inc_u_.push_back(VectorXd::Ones(d.nu)); inc_x_.push_back(VectorXd::Ones(d.nx)); inc_g_.push_back(VectorXd::Ones(d.ng));
  }
}

ScalingInfo QpScaling::compute(const OcpQp& qp, const ScalingSettings& st) {
  const int N = qp.horizon();
  for (int k = 0; k <= N; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    scaled_.stage(k) = qp.stage(k);  // same sizes: storage is reused
    du_[ks].setOnes(); dx_[ks].setOnes(); eg_[ks].setOnes();
  }
  scaled_.x0() = qp.x0();
  auto clampInc = [&](double cumulative, double inc) {
    const double target = std::clamp(cumulative * inc, st.min_factor, st.max_factor);
    return target / cumulative;
  };

  // ---- modified Ruiz iterations on the matrices (bounds and vectors are set at the end) -----------
  for (int it = 0; it < st.iterations; ++it) {
    for (int k = 0; k <= N; ++k) {
      const auto ks = static_cast<std::size_t>(k);
      const StageQp& s = scaled_.stage(k);
      const StageDims& d = qp.dims(k);
      for (int j = 0; j < d.nu; ++j) {
        double n = std::max({colInf(s.R, j), rowInf(s.S, j), k < N ? colInf(s.B, j) : 0.0});
        for (int r = 0; r < d.ng; ++r)
          if (active(s.mask_lg, s.mask_ug, r)) n = std::max(n, std::abs(s.D(r, j)));
        for (int i = 0; i < d.nbu; ++i)
          if (s.idxbu[static_cast<std::size_t>(i)] == j && active(s.mask_lbu, s.mask_ubu, i)) n = std::max(n, 1.0);
        inc_u_[ks](j) = n > 0.0 ? clampInc(du_[ks](j), 1.0 / std::sqrt(n)) : 1.0;
      }
      for (int j = 0; j < d.nx; ++j) {
        if (k == 0) { inc_x_[ks](j) = 1.0; continue; }  // x_0 is eliminated: not a variable
        double n = std::max({colInf(s.Q, j), colInf(s.S, j), k < N ? colInf(s.A, j) : 0.0});
        for (int r = 0; r < d.ng; ++r)
          if (active(s.mask_lg, s.mask_ug, r)) n = std::max(n, std::abs(s.C(r, j)));
        for (int i = 0; i < d.nbx; ++i)
          if (s.idxbx[static_cast<std::size_t>(i)] == j && active(s.mask_lbx, s.mask_ubx, i)) n = std::max(n, 1.0);
        inc_x_[ks](j) = n > 0.0 ? clampInc(dx_[ks](j), 1.0 / std::sqrt(n)) : 1.0;
      }
      for (int r = 0; r < d.ng; ++r) {
        double m = rowInf(s.D, r);
        if (k > 0) m = std::max(m, rowInf(s.C, r));
        inc_g_[ks](r) = active(s.mask_lg, s.mask_ug, r) && m > 0.0 ? clampInc(eg_[ks](r), 1.0 / std::sqrt(m)) : 1.0;
      }
    }
    // Apply the increments to the matrices; dynamics rows are tied to the next state's factor.
    for (int k = 0; k <= N; ++k) {
      const auto ks = static_cast<std::size_t>(k);
      StageQp& s = scaled_.stage(k);
      const VectorXd& iu = inc_u_[ks];
      const VectorXd& ix = inc_x_[ks];
      const VectorXd& ig = inc_g_[ks];
      s.R = iu.asDiagonal() * s.R * iu.asDiagonal();
      s.S = iu.asDiagonal() * s.S * ix.asDiagonal();
      s.Q = ix.asDiagonal() * s.Q * ix.asDiagonal();
      if (k < N) {
        const VectorXd& ix1 = inc_x_[ks + 1];
        for (Eigen::Index i = 0; i < s.A.rows(); ++i) {
          s.A.row(i) /= ix1(i);
          s.B.row(i) /= ix1(i);
        }
        s.A = s.A * ix.asDiagonal();
        s.B = s.B * iu.asDiagonal();
      }
      s.C = ig.asDiagonal() * s.C * ix.asDiagonal();
      s.D = ig.asDiagonal() * s.D * iu.asDiagonal();
      du_[ks].array() *= iu.array();
      dx_[ks].array() *= ix.array();
      eg_[ks].array() *= ig.array();
    }
  }

  // ---- cost factor ---------------------------------------------------------------------------
  c_ = 1.0;
  if (st.cost_scaling) {
    double sum = 0.0, gmax = 0.0;
    int cols = 0;
    for (int k = 0; k <= N; ++k) {
      const StageQp& s = scaled_.stage(k);
      const auto ks = static_cast<std::size_t>(k);
      for (int j = 0; j < qp.dims(k).nu; ++j) {
        sum += std::max(colInf(s.R, j), rowInf(s.S, j));
        ++cols;
        gmax = std::max(gmax, std::abs(du_[ks](j) * qp.stage(k).r(j)));
      }
      if (k == 0) continue;
      for (int j = 0; j < qp.dims(k).nx; ++j) {
        sum += std::max(colInf(s.Q, j), colInf(s.S, j));
        ++cols;
        gmax = std::max(gmax, std::abs(dx_[ks](j) * qp.stage(k).q(j)));
      }
    }
    const double scale = std::max(cols > 0 ? sum / cols : 0.0, gmax);
    if (scale > 0.0) c_ = std::clamp(1.0 / scale, st.min_factor, st.max_factor);
  }

  // ---- vectors, bounds, soft penalties from the original data and the cumulative factors -----------
  ScalingInfo info;
  info.cost_factor = c_;
  info.min_variable_factor = info.max_variable_factor = 1.0;
  info.min_row_factor = info.max_row_factor = 1.0;
  for (int k = 0; k <= N; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    const StageQp& o = qp.stage(k);
    StageQp& s = scaled_.stage(k);
    const StageDims& d = qp.dims(k);
    const VectorXd& du = du_[ks];
    const VectorXd& dx = dx_[ks];
    const VectorXd& eg = eg_[ks];
    s.R *= c_; s.S *= c_; s.Q *= c_;
    s.r = c_ * du.cwiseProduct(o.r);
    s.q = c_ * dx.cwiseProduct(o.q);
    if (k < N) s.b = o.b.cwiseQuotient(dx_[ks + 1]);
    for (int i = 0; i < d.nbu; ++i) {
      const double f = du(o.idxbu[static_cast<std::size_t>(i)]);
      s.lbu(i) = o.lbu(i) / f; s.ubu(i) = o.ubu(i) / f;
    }
    for (int i = 0; i < d.nbx; ++i) {
      const double f = dx(o.idxbx[static_cast<std::size_t>(i)]);
      s.lbx(i) = o.lbx(i) / f; s.ubx(i) = o.ubx(i) / f;
    }
    s.lg = eg.cwiseProduct(o.lg);
    s.ug = eg.cwiseProduct(o.ug);
    for (int j = 0; j < d.ns; ++j) {
      const int row = o.idxs[static_cast<std::size_t>(j)];
      double rho;
      if (row < d.nbu) rho = 1.0 / du(o.idxbu[static_cast<std::size_t>(row)]);
      else if (row < d.nbu + d.nbx) rho = 1.0 / dx(o.idxbx[static_cast<std::size_t>(row - d.nbu)]);
      else rho = eg(row - d.nbu - d.nbx);
      rho_[ks](j) = rho;
      s.zl(j) = c_ * o.zl(j) / rho; s.zu(j) = c_ * o.zu(j) / rho;
      s.Zl(j) = c_ * o.Zl(j) / (rho * rho); s.Zu(j) = c_ * o.Zu(j) / (rho * rho);
    }
    if (d.nu > 0) {
      info.min_variable_factor = std::min(info.min_variable_factor, du.minCoeff());
      info.max_variable_factor = std::max(info.max_variable_factor, du.maxCoeff());
    }
    if (k > 0 && d.nx > 0) {
      info.min_variable_factor = std::min(info.min_variable_factor, dx.minCoeff());
      info.max_variable_factor = std::max(info.max_variable_factor, dx.maxCoeff());
    }
    if (d.ng > 0) {
      info.min_row_factor = std::min(info.min_row_factor, eg.minCoeff());
      info.max_row_factor = std::max(info.max_row_factor, eg.maxCoeff());
    }
  }
  return info;
}

void QpScaling::scaleWarmStart(const OcpQpSolution& o, OcpQpSolution& s) const {
  for (std::size_t k = 0; k < du_.size(); ++k) {
    s.x[k] = o.x[k].cwiseQuotient(dx_[k]);
    s.u[k] = o.u[k].cwiseQuotient(du_[k]);
    s.sl[k] = o.sl[k].cwiseProduct(rho_[k]);
    s.su[k] = o.su[k].cwiseProduct(rho_[k]);
  }
}

void QpScaling::unscale(const OcpQpSolution& s, OcpQpSolution& o) const {
  const std::size_t n = du_.size();
  for (std::size_t k = 0; k < n; ++k) {
    const StageQp& q = scaled_.stage(static_cast<int>(k));
    o.x[k] = s.x[k].cwiseProduct(dx_[k]);
    o.u[k] = s.u[k].cwiseProduct(du_[k]);
    if (k + 1 < n) o.pi[k] = s.pi[k].cwiseQuotient(dx_[k + 1]) / c_;
    for (Eigen::Index i = 0; i < o.lam_lbu[k].size(); ++i) {
      const double f = du_[k](q.idxbu[static_cast<std::size_t>(i)]) * c_;
      o.lam_lbu[k](i) = s.lam_lbu[k](i) / f; o.lam_ubu[k](i) = s.lam_ubu[k](i) / f;
    }
    for (Eigen::Index i = 0; i < o.lam_lbx[k].size(); ++i) {
      const double f = dx_[k](q.idxbx[static_cast<std::size_t>(i)]) * c_;
      o.lam_lbx[k](i) = s.lam_lbx[k](i) / f; o.lam_ubx[k](i) = s.lam_ubx[k](i) / f;
    }
    o.lam_lg[k] = s.lam_lg[k].cwiseProduct(eg_[k]) / c_;
    o.lam_ug[k] = s.lam_ug[k].cwiseProduct(eg_[k]) / c_;
    o.sl[k] = s.sl[k].cwiseQuotient(rho_[k]);
    o.su[k] = s.su[k].cwiseQuotient(rho_[k]);
    o.lam_ls[k] = s.lam_ls[k].cwiseProduct(rho_[k]) / c_;
    o.lam_us[k] = s.lam_us[k].cwiseProduct(rho_[k]) / c_;
  }
}

}  // namespace hc::ocp
