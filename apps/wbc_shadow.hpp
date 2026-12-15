// Alternative WBC formulations on identical inputs (D-061; diagnostics): the plant is driven by one controller; every shadow
// controller receives the same state at the same time (hence the same references, contacts and phases) and only computes.
// Tick-to-tick torque changes of a shadow are then the formulation's own, not the closed loop's. Per shadow also the local
// gain d tau / d (CoM acceleration reference) from re-solving the same tick, the active hard rows and the level residuals.
#pragma once

#include "humanoid_common/config.hpp"
#include "humanoid_controllers/wbc_demo_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace hc::apps {

class WbcShadow {
 public:
  // spec: NAME=CONFIG_FILE[,section.key=value...]
  WbcShadow(const model::RobotModel& robot, const std::string& spec, controllers::Demo demo, const common::RobotState& s0, const std::string& csv)
      : nj_(robot.kNj) {
    const auto eq = spec.find('=');
    if (eq == std::string::npos) throw std::runtime_error("--shadow expects NAME=CONFIG[,key=value...], got " + spec);
    name_ = spec.substr(0, eq);
    std::stringstream ss(spec.substr(eq + 1));
    std::string item;
    std::getline(ss, item, ',');
    common::Config c = common::Config::fromFile(item);
    while (std::getline(ss, item, ',')) {
      const auto e = item.find('=');
      c.set(item.substr(0, e), item.substr(e + 1));
    }
    ctl_ = std::make_unique<controllers::WbcDemoController>(robot, c, demo);
    ctl_->initialize(s0);
    cmd_.resize(nj_);
    if (!csv.empty()) {
      f_ = std::fopen((csv + "_" + name_ + ".csv").c_str(), "w");
      std::fprintf(f_, "t,phase,ok,rate_max,rate_joint,active_l,active_r,active_tau,active_changes,res,dof,gain_x,gain_y,gain_z,fz_l,fz_r,acom_err,reason\n");
    }
  }
  ~WbcShadow() {
    if (f_) std::fclose(f_);
  }
  void tick(double t, const common::RobotState& st, double dt, const std::vector<std::string>& joints, bool gains) {
    const wbc::WbcOutput& o = ctl_->update(t, st, cmd_);
    ++ticks_;
    if (!o.ok) ++failures_;
    const bool ok = o.ok;
    // active hard rows: cone rows per foot, torque limits
    const auto p = ctl_->wbc().lastProblem();
    const Eigen::VectorXd c = *p.Cs * *p.zs;
    std::vector<signed char> act(static_cast<std::size_t>(c.size()), 0);
    for (Eigen::Index i = 0; i < c.size(); ++i) {
      if ((*p.u)(i) < qp::kInf && (*p.u)(i) - c(i) <= 1e-6 * (1 + std::abs((*p.u)(i)))) act[static_cast<std::size_t>(i)] = 1;
      else if ((*p.l)(i) > -qp::kInf && c(i) - (*p.l)(i) <= 1e-6 * (1 + std::abs((*p.l)(i)))) act[static_cast<std::size_t>(i)] = -1;
    }
    int al = 0, ar = 0, at = 0, row = 0, changes = 0;
    for (int f = 0; f < 2; ++f)
      if (ctl_->wbc().contactActive(f))
        for (int i = 0; i < 16; ++i, ++row) (f ? ar : al) += act[static_cast<std::size_t>(row)] != 0;
    for (int i = 0; i < nj_; ++i, ++row) at += act[static_cast<std::size_t>(row)] != 0;
    if (act.size() == act_.size())
      for (std::size_t i = 0; i < act.size(); ++i) changes += act[i] != act_[i];
    act_ = act;
    double mx = 0.0;
    int jm = 0;
    if (ok && have_ && t > 0.5) {
      for (int j = 0; j < nj_; ++j) {
        const double r = std::abs(o.tau(j) - tau_(j)) / dt;
        if (r > mx) {
          mx = r;
          jm = j;
        }
      }
      rate_.push_back(mx);
    }
    tau_ = o.tau;
    have_ = ok;
    std::string res, dof;
    for (const auto& l : o.lex.levels) {
      char b[24];
      std::snprintf(b, sizeof b, "%s%.2g", res.empty() ? "" : "/", l.residual);
      res += b;
      std::snprintf(b, sizeof b, "%s%d", dof.empty() ? "" : "/", l.dof_after);
      dof += b;
    }
    const std::string reason = o.reason[0] ? o.reason : "-";
    const double fl = o.wrench[0](2), fr = o.wrench[1](2);
    auto& com = ctl_->wbc().taskAs<wbc::ComTask>("com");
    const double acom_err = ok ? (com.A.leftCols(st.v.size()) * o.a - com.b).norm() : std::nan("");
    double g[3] = {std::nan(""), std::nan(""), std::nan("")};
    if (gains && ok) {
      const double h = 1e-3;  // [m/s^2]
      const Eigen::Vector3d keep = com.ddc_ref;
      for (int k = 0; k < 3; ++k) {
        Eigen::VectorXd tp[2];
        bool both = true;
        for (int s = 0; s < 2; ++s) {
          com.ddc_ref = keep + (s ? -h : h) * Eigen::Vector3d::Unit(k);
          const auto& q = ctl_->wbc().solve(st.q, st.v, t);
          both = both && q.ok;
          tp[s] = q.tau;
        }
        if (both) {
          g[k] = (tp[0] - tp[1]).norm() / (2 * h);
          gain_.push_back(g[k]);
        }
      }
      com.ddc_ref = keep;
      ctl_->wbc().solve(st.q, st.v, t);
    }
    if (f_)
      std::fprintf(f_, "%.3f,%s,%d,%.1f,%s,%d,%d,%d,%d,%s,%s,%.4g,%.4g,%.4g,%.2f,%.2f,%.4g,%s\n", t, ctl_->status().phase.c_str(), ok, mx,
                   joints[static_cast<std::size_t>(jm)].c_str(), al, ar, at, changes, res.c_str(), dof.c_str(), g[0], g[1], g[2], fl, fr, acom_err, reason.c_str());
  }
  void print() {
    auto pct = [](std::vector<double>& v, double p) {
      if (v.empty()) return std::nan("");
      std::sort(v.begin(), v.end());
      return v[std::min(v.size() - 1, static_cast<std::size_t>(p * static_cast<double>(v.size())))];
    };
    std::printf("shadow %-22s ticks %ld, not ok %ld | torque rate per tick P50 %.0f P95 %.0f P99 %.0f max %.0f N m/s | |d tau|/d a_com P50 %.0f P95 %.0f P99 %.0f max %.0f N m/(m/s^2)\n",
                name_.c_str(), ticks_, failures_, pct(rate_, 0.5), pct(rate_, 0.95), pct(rate_, 0.99), pct(rate_, 1.0), pct(gain_, 0.5), pct(gain_, 0.95),
                pct(gain_, 0.99), pct(gain_, 1.0));
  }

 private:
  int nj_;
  std::string name_;
  std::unique_ptr<controllers::WbcDemoController> ctl_;
  common::MotorCommand cmd_;
  std::FILE* f_ = nullptr;
  Eigen::VectorXd tau_;
  bool have_ = false;
  std::vector<signed char> act_;
  std::vector<double> rate_, gain_;
  long ticks_ = 0, failures_ = 0;
};

}  // namespace hc::apps
