// How accurate is the MPC's discretization in continuous time? (D-065, D-066; diagnostics, lockstep.) Plans of a closed-loop
// run against the independent ReferenceIntegrator (adaptive Dormand-Prince, held inputs):
//   step     one stage from the plan's own states, every integrator; the largest error over the plan's stages;
//   rollout  the plan's inputs from its first state over the horizon, every integrator; the error at the end;
//   plan     the plan itself, as published (made with the run's integrator): its state after k stages against the reference
//            rollout, and how far the reference moves the soles that the plan holds in contact since stage 0.
// The contact forces act at fixed points while a sole is loaded (a foot standing still); "kin" rows use the points as the
// kinematics move them.
#pragma once

#include "humanoid_interface/centroidal_ocp.hpp"
#include "humanoid_interface/reference_integrator.hpp"
#include "humanoid_model/robot_model.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/spatial/explog.hpp>

#include <algorithm>
#include <array>
#include <cstdio>
#include <memory>
#include <vector>

namespace hc::apps {

class IntegrationStudy {
 public:
  static constexpr std::array<mpc::Integrator, 4> kMethods{{mpc::Integrator::Euler, mpc::Integrator::Midpoint, mpc::Integrator::Analytic, mpc::Integrator::Hybrid}};

  IntegrationStudy(const model::RobotModel& robot, int horizon, double dt, std::FILE* f) : robot_(robot), dt_(dt), f_(f), ref_(robot), d_(robot.model()) {
    for (auto m : kMethods) {
      mpc::CentroidalSettings s;
      s.N = horizon;
      s.dt = dt;
      s.integrator = m;
      ocp_.push_back(std::make_unique<mpc::CentroidalOcp>(robot, s));  // only its dynamics rows are used
    }
    e_.allocate(ocp_[0]->structure(0), mpc::CentroidalOcp::kNxq, mpc::CentroidalOcp::kNx);
    std::fprintf(f_, "t,kind,method,stage,com_vel,ang_mom,pos,ori,joint,sole_mm,sole_mrad\n");
  }

  void plan(double t, const std::vector<Eigen::VectorXd>& xs, const std::vector<Eigen::VectorXd>& us, const mpc::CentroidalOcp& source) {
    using Foot = mpc::ReferenceIntegrator::FootPoint;
    const int N = static_cast<int>(us.size());
    for (const Foot foot : {Foot::Fixed, Foot::Kinematic}) {
      std::array<std::array<double, 5>, 4> worst{};
      std::array<Eigen::VectorXd, 4> roll;
      roll.fill(xs[0]);
      Eigen::VectorXd r = xs[0];
      for (int k = 0; k < N; ++k) {
        const auto ks = static_cast<std::size_t>(k);
        const Eigen::VectorXd y = ref_.integrate(xs[ks], us[ks], dt_, foot);
        for (std::size_t m = 0; m < 4; ++m) {
          const auto e = error(y, step(m, xs[ks], us[ks]));
          for (std::size_t i = 0; i < 5; ++i) worst[m][i] = std::max(worst[m][i], e[i]);
          roll[m] = step(m, roll[m], us[ks]);
        }
        r = ref_.integrate(r, us[ks], dt_, foot);
      }
      for (std::size_t m = 0; m < 4; ++m) {
        row(t, foot == Foot::Fixed ? "step" : "step_kin", mpc::toString(kMethods[m]), N, worst[m], 0, 0);
        row(t, foot == Foot::Fixed ? "rollout" : "rollout_kin", mpc::toString(kMethods[m]), N, error(r, roll[m]), 0, 0);
      }
    }
    Eigen::VectorXd r = xs[0];
    pinocchio::SE3 start[2];
    soles(r, start);
    bool held[2] = {true, true};
    for (int k = 0; k < N; ++k) {
      const auto ks = static_cast<std::size_t>(k);
      for (int i = 0; i < 2; ++i) held[i] = held[i] && source.stance(k, static_cast<model::Side>(i));
      r = ref_.integrate(r, us[ks], dt_, mpc::ReferenceIntegrator::FootPoint::Fixed);
      const int n = k + 1;
      if (n != 1 && n != 2 && n != 3 && n != 5 && n != 10 && n != N) continue;
      pinocchio::SE3 now[2];
      soles(r, now);
      double mm = 0.0, mrad = 0.0;
      for (int i = 0; i < 2; ++i)
        if (held[i]) {
          mm = std::max(mm, 1e3 * (now[i].translation() - start[i].translation()).norm());
          mrad = std::max(mrad, 1e3 * pinocchio::log3(Eigen::Matrix3d(start[i].rotation().transpose() * now[i].rotation())).norm());
        }
      row(t, "plan", "run", n, error(r, xs[static_cast<std::size_t>(n)]), mm, mrad);
    }
  }

 private:
  Eigen::VectorXd step(std::size_t m, const Eigen::VectorXd& x, const Eigen::VectorXd& u) {
    ocp_[m]->evaluate(0, x, u, false, e_);
    return e_.f;
  }
  void soles(const Eigen::VectorXd& x, pinocchio::SE3 p[2]) {
    pinocchio::framesForwardKinematics(robot_.model(), d_, Eigen::VectorXd(x.tail(30)));
    for (int i = 0; i < 2; ++i) p[i] = d_.oMf[robot_.soleFrame(static_cast<model::Side>(i))];
  }
  std::array<double, 5> error(const Eigen::VectorXd& a, const Eigen::VectorXd& b) {
    ocp_[0]->difference(0, a, b, v_);
    return {v_.head<3>().norm(), v_.segment<3>(3).norm(), v_.segment<3>(6).norm(), v_.segment<3>(9).norm(), v_.tail<23>().lpNorm<Eigen::Infinity>()};
  }
  void row(double t, const char* kind, const char* m, int k, const std::array<double, 5>& e, double mm, double mrad) {
    std::fprintf(f_, "%.3f,%s,%s,%d,%.3e,%.3e,%.3e,%.3e,%.3e,%.4g,%.4g\n", t, kind, m, k, e[0], e[1], e[2], e[3], e[4], mm, mrad);
  }

  const model::RobotModel& robot_;
  double dt_;
  std::FILE* f_;
  mpc::ReferenceIntegrator ref_;
  pinocchio::Data d_;
  std::vector<std::unique_ptr<mpc::CentroidalOcp>> ocp_;
  ocp::StageEvaluation e_;
  Eigen::VectorXd v_;
};

}  // namespace hc::apps
