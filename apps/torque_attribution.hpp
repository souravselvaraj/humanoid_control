// Why does a plan's joint torque prediction differ from the WBC's torque? (D-064; diagnostics, lockstep.) Two logs, joined
// and analysed by scripts/torque_attribution.py:
//   PREFIX_plans.csv  per published plan: its t0 and the predicted torques of every stage, for three acceleration models
//                     (fd: base and joint accelerations from the stage velocities; bal: base acceleration balancing the
//                     plan's wrenches; bal0: the same with zero joint accelerations);
//   PREFIX_ticks.csv  per control tick: the WBC's torque (wbc), and shadow solutions of the same tick without any feedback
//                     (every task gain and the contact stabilization zero): at the measured state (ff); at the state of the
//                     policy in force (ref); there with the plan's contact wrenches enforced by weight (lam); and with the
//                     plan's pelvis and joint accelerations as references as well (acc).
// The difference between the WBC's torque and a prediction then splits into terms that add up exactly:
//   tau - plan(n,k) = [wbc - ff] feedback + [ff - ref] state deviation + [ref - lam] contact wrench choice
//                   + [lam - acc] accelerations the WBC is not told + [acc - plan in force] remaining model difference
//                   + [plan in force - plan(n,k)] replanning
#pragma once

#include "humanoid_controllers/mpc_wbc_controller.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mpc/plan_dynamics.hpp"
#include "humanoid_wbc/tasks.hpp"

#include <Eigen/Geometry>

#include <array>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace hc::apps {

class TorqueAttribution {
 public:
  TorqueAttribution(const model::RobotModel& robot, int horizon, double dt, const std::string& prefix) : dyn_(robot, horizon), dt_(dt), nj_(robot.kNj) {
    plans_ = std::fopen((prefix + "_plans.csv").c_str(), "w");
    ticks_ = std::fopen((prefix + "_ticks.csv").c_str(), "w");
    if (!plans_ || !ticks_) throw std::runtime_error("cannot open " + prefix + "_{plans,ticks}.csv");
    std::fprintf(plans_, "t0,model,stage,stance_l,stance_r,base_residual");
    std::fprintf(ticks_, "t,policy_t0,contact_l,contact_r,ok,ff_ok,shadows_ok");
    for (const char* k : {"wbc", "ff", "ref", "lam", "acc"})
      for (const auto& n : robot.jointNames()) std::fprintf(ticks_, ",%s:%s", k, n.c_str());
    for (const auto& n : robot.jointNames()) std::fprintf(plans_, ",%s", n.c_str());
    std::fprintf(plans_, "\n");
    std::fprintf(ticks_, "\n");
    effort_ = robot.limits().effort;
    std::FILE* e = std::fopen((prefix + "_effort.csv").c_str(), "w");
    for (int j = 0; e && j < nj_; ++j) std::fprintf(e, "%s,%.6g\n", robot.jointNames()[static_cast<std::size_t>(j)].c_str(), effort_(j));
    if (e) std::fclose(e);
  }
  ~TorqueAttribution() {
    if (plans_) std::fclose(plans_);
    if (ticks_) std::fclose(ticks_);
  }
  TorqueAttribution(const TorqueAttribution&) = delete;
  TorqueAttribution& operator=(const TorqueAttribution&) = delete;

  void plan(double t0, const mpc::CentroidalMpc& mpc) {
    static constexpr std::pair<const char*, int> kModels[] = {{"fd", 0}, {"bal", 1}, {"bal0", 2}};
    for (const auto& [name, id] : kModels) {
      dyn_.base_acceleration = id == 0 ? mpc::BaseAcceleration::FiniteDifference : mpc::BaseAcceleration::Balanced;
      dyn_.joint_acceleration = id != 2;
      const mpc::PlanTorques& p = dyn_.evaluate(mpc.plannedStates(), mpc.plannedInputs(), dt_);
      for (int k = 0; k < p.stages; ++k) {
        std::fprintf(plans_, "%.3f,%s,%d,%d,%d,%.4g", t0, name, k, mpc.ocp().stance(k, model::Side::Left), mpc.ocp().stance(k, model::Side::Right),
                     p.base_residual[static_cast<std::size_t>(k)]);
        for (int j = 0; j < nj_; ++j) std::fprintf(plans_, ",%.5g", dyn_.torque(k)(j));
        std::fprintf(plans_, "\n");
      }
      if (id == 1) {  // the accelerations consistent with the plan's wrenches, for the shadow solutions
        recent_[next_].t0 = t0;
        recent_[next_].a.resize(static_cast<std::size_t>(p.stages));
        for (int k = 0; k < p.stages; ++k) recent_[next_].a[static_cast<std::size_t>(k)] = dyn_.acceleration(k);
        next_ = (next_ + 1) % recent_.size();
      }
    }
  }

  // After the controller's tick; the nominal problem is solved again last, so the WBC is left as the controller left it.
  void tick(double t, controllers::MpcWbcController& ctl, const Eigen::VectorXd& q, const Eigen::VectorXd& v, const wbc::WbcOutput& out) {
    const auto& s = ctl.status();
    if (!s.policy_ok || !out.ok) return;
    const Eigen::VectorXd tau = out.tau;
    auto& w = ctl.wbc();
    const double ckp = w.settings().contact_kp, ckd = w.settings().contact_kd;
    w.settings().contact_kp = w.settings().contact_kd = 0.0;
    gains_.clear();
    for (const auto& tk : w.tasks()) {
      wbc::Task* p = tk.get();
      if (auto* x = dynamic_cast<wbc::ComTask*>(p)) zero(x->kp, x->kd);
      else if (auto* x2 = dynamic_cast<wbc::FrameOrientationTask*>(p)) zero(x2->kp, x2->kd);
      else if (auto* x3 = dynamic_cast<wbc::FramePositionTask*>(p)) zero(x3->kp, x3->kd);
      else if (auto* x4 = dynamic_cast<wbc::PostureTask*>(p)) zero(x4->kp, x4->kd);
      else if (auto* x5 = dynamic_cast<wbc::MomentumTask*>(p))
        for (int i = 0; i < 6; ++i) zero(x5->gain(i));
    }
    const wbc::WbcOutput& a = w.solve(q, v, t);
    const bool ff_ok = a.ok;
    const Eigen::VectorXd ff = a.tau;
    const wbc::WbcOutput& b = w.solve(s.sample.q, s.sample.v, t);
    bool ref_ok = b.ok;
    const Eigen::VectorXd ref = b.tau;
    // The plan's wrenches, enforced by weight (only where the controller tracks them: not while a foot unloads).
    std::vector<std::pair<wbc::WrenchTask*, Eigen::VectorXd>> weights;
    for (const char* side : {"left_wrench", "right_wrench"}) {
      auto& wt = w.taskAs<wbc::WrenchTask>(side);
      weights.emplace_back(&wt, wt.weight);
      wt.weight *= 1e4;
    }
    const wbc::WbcOutput& c = w.solve(s.sample.q, s.sample.v, t);
    ref_ok = ref_ok && c.ok;
    const Eigen::VectorXd lam = c.tau;
    // ... and its accelerations: pelvis (world axes: R times the LOCAL one) and joints.
    auto& base = w.taskAs<wbc::FrameOrientationTask>("base_orientation");
    auto& post = w.taskAs<wbc::PostureTask>("posture");
    const Eigen::Vector3d dw = base.dw_ref;
    const Eigen::VectorXd ddq = post.ddq_ref;
    bool have_acc = false;
    for (const auto& r : recent_)
      if (std::abs(r.t0 - (t - s.policy_age)) < 1e-6 && s.sample.stage < static_cast<int>(r.a.size())) {
        const Eigen::VectorXd& acc = r.a[static_cast<std::size_t>(s.sample.stage)];
        const Eigen::Quaterniond qb(s.sample.q(6), s.sample.q(3), s.sample.q(4), s.sample.q(5));  // Pinocchio (x, y, z, w)
        base.dw_ref = qb * Eigen::Vector3d(acc.segment<3>(3));
        post.ddq_ref = acc.tail(nj_);
        have_acc = true;
      }
    const wbc::WbcOutput& e = w.solve(s.sample.q, s.sample.v, t);
    ref_ok = ref_ok && e.ok && have_acc;
    const Eigen::VectorXd acct = e.tau;
    base.dw_ref = dw;
    post.ddq_ref = ddq;
    for (auto& [task, weight] : weights) task->weight = weight;
    for (auto it = gains_.rbegin(); it != gains_.rend(); ++it) *it->first = it->second;
    w.settings().contact_kp = ckp;
    w.settings().contact_kd = ckd;
    w.solve(q, v, t);
    std::fprintf(ticks_, "%.3f,%.3f,%d,%d,1,%d,%d", t, t - s.policy_age, s.contact[0], s.contact[1], ff_ok, ref_ok);
    for (const Eigen::VectorXd* x : {&tau, &ff, &ref, &lam, &acct})
      for (int j = 0; j < nj_; ++j) std::fprintf(ticks_, ",%.5g", (*x)(j));
    std::fprintf(ticks_, "\n");
  }

 private:
  template <class... T>
  void zero(T&... g) {
    ((gains_.emplace_back(&g, g), g = 0.0), ...);
  }
  mpc::PlanDynamics dyn_;
  double dt_;
  int nj_;
  Eigen::VectorXd effort_;
  std::FILE *plans_ = nullptr, *ticks_ = nullptr;
  std::vector<std::pair<double*, double>> gains_;
  struct PlanAcceleration {
    double t0 = -1.0;
    std::vector<Eigen::VectorXd> a;
  };
  std::array<PlanAcceleration, 8> recent_;
  std::size_t next_ = 0;
};

}  // namespace hc::apps
