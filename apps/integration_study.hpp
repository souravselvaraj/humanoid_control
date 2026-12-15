// How accurate is the MPC's discretization? (D-065; diagnostics, lockstep.) Every plan of a closed-loop run is integrated
// again from its own states and inputs (inputs held over a stage, as in the OCP) with three one-step methods on the
// manifold (R^6 x SE(3) x R^23): the OCP's explicit Euler, the explicit midpoint rule and a four-stage Runge-Kutta rule in
// exponential coordinates; the reference is the last with 32 substeps per stage. The vector field is the OCP's own.
#pragma once

#include "humanoid_interface/centroidal_ocp.hpp"
#include "humanoid_model/robot_model.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <vector>

namespace hc::apps {

class IntegrationStudy {
 public:
  static constexpr int kMethods = 3;
  static constexpr const char* kNames[kMethods] = {"euler", "midpoint", "rk4"};

  IntegrationStudy(const mpc::CentroidalOcp& ocp, double dt, std::FILE* f) : ocp_(ocp), dt_(dt), f_(f) {
    for (int k = 0; k < ocp.horizon(); ++k) {
      e_.emplace_back();
      e_.back().allocate(ocp.structure(k), mpc::CentroidalOcp::kNxq, mpc::CentroidalOcp::kNx);
    }
    std::fprintf(f_, "t,kind,method,com_vel,ang_mom,pos,ori,joint\n");
  }

  // One row per method: the largest one-stage error over the plan ("step"), and the error at the end of the horizon of the
  // inputs' open-loop rollout from the plan's first state ("rollout"). Units: m/s, m^2/s, m, rad, rad.
  void plan(double t, const std::vector<Eigen::VectorXd>& xs, const std::vector<Eigen::VectorXd>& us) {
    const int N = static_cast<int>(us.size());
    std::array<std::array<double, 5>, kMethods> worst{};
    std::array<Eigen::VectorXd, kMethods> roll;
    roll.fill(xs[0]);
    Eigen::VectorXd ref = xs[0], y, z;
    for (int k = 0; k < N; ++k) {
      const auto ks = static_cast<std::size_t>(k);
      rk4(k, xs[ks], us[ks], 32, y);
      for (int m = 0; m < kMethods; ++m) {
        step(m, k, xs[ks], us[ks], z);
        const auto e = error(k, y, z);
        for (std::size_t i = 0; i < 5; ++i) worst[static_cast<std::size_t>(m)][i] = std::max(worst[static_cast<std::size_t>(m)][i], e[i]);
        step(m, k, roll[static_cast<std::size_t>(m)], us[ks], z);
        roll[static_cast<std::size_t>(m)] = z;
      }
      rk4(k, ref, us[ks], 32, y);
      ref = y;
    }
    for (int m = 0; m < kMethods; ++m) {
      row(t, "step", m, worst[static_cast<std::size_t>(m)]);
      row(t, "rollout", m, error(N - 1, ref, roll[static_cast<std::size_t>(m)]));
    }
  }

 private:
  // The vector field as a tangent vector (hbar_dot, v): the OCP's Euler step is x (+) dt f(x, u).
  void field(int k, const Eigen::VectorXd& x, const Eigen::VectorXd& u, Eigen::VectorXd& d) {
    auto& e = e_[static_cast<std::size_t>(k)];
    ocp_.evaluate(k, x, u, false, e);
    ocp_.difference(k, x, e.f, d);
    d /= dt_;
  }
  void step(int method, int k, const Eigen::VectorXd& x, const Eigen::VectorXd& u, Eigen::VectorXd& out) {
    if (method == 0) {
      field(k, x, u, k1_);
      ocp_.integrate(k, x, dt_ * k1_, out);
    } else if (method == 1) {
      field(k, x, u, k1_);
      ocp_.integrate(k, x, 0.5 * dt_ * k1_, xm_);
      field(k, xm_, u, k2_);
      ocp_.integrate(k, x, dt_ * k2_, out);
    } else {
      rk4(k, x, u, 1, out);
    }
  }
  void rk4(int k, const Eigen::VectorXd& x0, const Eigen::VectorXd& u, int substeps, Eigen::VectorXd& out) {
    const double h = dt_ / substeps;
    Eigen::VectorXd x = x0;
    for (int s = 0; s < substeps; ++s) {
      field(k, x, u, k1_);
      ocp_.integrate(k, x, 0.5 * h * k1_, xm_);
      field(k, xm_, u, k2_);
      ocp_.integrate(k, x, 0.5 * h * k2_, xm_);
      field(k, xm_, u, k3_);
      ocp_.integrate(k, x, h * k3_, xm_);
      field(k, xm_, u, k4_);
      ocp_.integrate(k, x, h / 6.0 * (k1_ + 2.0 * k2_ + 2.0 * k3_ + k4_), out);
      x = out;
    }
  }
  std::array<double, 5> error(int k, const Eigen::VectorXd& a, const Eigen::VectorXd& b) {
    ocp_.difference(k, a, b, d_);
    return {d_.head<3>().norm(), d_.segment<3>(3).norm(), d_.segment<3>(6).norm(), d_.segment<3>(9).norm(), d_.tail<23>().lpNorm<Eigen::Infinity>()};
  }
  void row(double t, const char* kind, int m, const std::array<double, 5>& e) {
    std::fprintf(f_, "%.3f,%s,%s,%.3e,%.3e,%.3e,%.3e,%.3e\n", t, kind, kNames[m], e[0], e[1], e[2], e[3], e[4]);
  }

  const mpc::CentroidalOcp& ocp_;
  double dt_;
  std::FILE* f_;
  std::vector<ocp::StageEvaluation> e_;
  Eigen::VectorXd k1_, k2_, k3_, k4_, xm_, d_;
};

}  // namespace hc::apps
