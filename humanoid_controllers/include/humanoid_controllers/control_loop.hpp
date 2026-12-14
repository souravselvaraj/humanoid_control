// One tick of the operational control path (review findings 3 and 8, D-040), the single implementation used by
// the simulation apps and the tests:
//   1. checkpoint 1: the observation is validated (SafetySupervisor::checkObservation; with bridging, D-050,
//      SafetySupervisor::assessObservation, which also classifies the packet and the link) BEFORE the estimator;
//   2. the estimator (contact-aided KF; its own input checks too), or a ground-truth state (simulation only);
//   3. checkpoint 2: the state is validated (SafetySupervisor::checkState) BEFORE Pinocchio, the planner, the
//      MPC or the WBC run on it. A tick failing 1 or 2 runs no controller;
//   4. the controller (it also guards its own input: common::stateUsable);
//   5. checkpoint 3: SafetySupervisor::apply repeats 1 and 2, checks the controller's health and the motor
//      command (sizes, finite values, PD gains), and passes, clamps or replaces the command.
// Without a supervisor (diagnostics only: --no-safety) steps 1, 3 and 5 are skipped.
// Real-time safe after the first ticks (no allocation; persistent buffers), like its parts.
#pragma once

#include "humanoid_common/types.hpp"
#include "humanoid_controllers/mpc_wbc_controller.hpp"
#include "humanoid_controllers/wbc_demo_controller.hpp"
#include "humanoid_estimation/kinematic_kf.hpp"
#include "humanoid_estimation/state_estimator.hpp"
#include "humanoid_safety/safety_supervisor.hpp"
#include "humanoid_wbc/whole_body_controller.hpp"

#include <cmath>
#include <cstdint>
#include <type_traits>

namespace hc::controllers {

template <class Controller>
class ControlLoop {
 public:
  // kf: the state estimator (KinematicKf or ErrorStateEkf); nullptr = ground-truth state (simulation); sup: nullptr = no
  // supervisor (diagnostics).
  ControlLoop(Controller& ctl, estimation::StateEstimator* kf, safety::SafetySupervisor* sup, int nq, int nv, int nj) : ctl_(ctl), kf_(kf), sup_(sup) {
    st_.q.setZero(nq);
    st_.v.setZero(nv);
    skipped_.reason = "skipped: invalid observation or state";
    skipped_.wrench.assign(2, Eigen::Matrix<double, 6, 1>::Zero());
    skipped_.tau.setZero(nj);
    skipped_.a.setZero(nv);
  }

  // t: controller time; now: the supervisor's clock; gt: the ground-truth state (used when kf is null; ignored
  // otherwise). inject_failure: fault injection (the controller is reported failed). Returns this tick's WBC
  // output (a "skipped" output when no controller ran).
  const wbc::WbcOutput& tick(double t, double now, const common::RobotObservation& obs, const common::RobotState* gt,
                             common::MotorCommand& cmd, bool inject_failure = false) {
    if (sup_ != nullptr && sup_->settings().bridge_observation_faults) {
      // D-050: the packet is classified against the last accepted one. Valid content newer than it (fresh or late)
      // updates the estimator; a fresh packet gives the estimate itself; otherwise, while the link is bridged, the
      // controller runs on the estimator's bounded extrapolation to now (Degraded); a lost link runs no controller.
      const safety::ObservationVerdict& v = sup_->assessObservation(now, obs);
      if (kf_ != nullptr) {
        if (v.use_for_estimator) kf_->update(obs, ctl_.contactConfidence());
        if (v.fresh) st_ = kf_->state();
        else if (v.bridge) kf_->extrapolate(static_cast<std::int64_t>(std::llround(now * 1e9)), st_);
        else st_ = kf_->state();  // aged: the state checkpoint refuses it
      } else if (gt != nullptr) {
        st_ = *gt;  // ground truth (simulation): unaffected by the sensor stream
      }
      obs_ok_ = v.fresh || v.bridge;
    } else {
      obs_ok_ = sup_ == nullptr || sup_->checkObservation(now, obs) == 0;
      if (kf_ != nullptr) {
        if (obs_ok_) kf_->update(obs, ctl_.contactConfidence());
        st_ = kf_->state();  // equal sizes: no allocation; keeps the estimate's own time stamp
      } else if (gt != nullptr) {
        st_ = *gt;
      }
    }
    state_ok_ = obs_ok_ && (sup_ == nullptr || sup_->checkState(now, st_) == 0);
    if (!state_ok_) ++skipped_ticks_;
    // (Pointer selection, not `cond ? ctl_.update(...) : skipped_`: with a const and a non-const operand the
    // conditional expression may materialize a copy of the whole output - allocations on every tick.)
    const wbc::WbcOutput* outp = &skipped_;
    if (state_ok_) outp = &ctl_.update(t, st_, cmd);
    const wbc::WbcOutput& out = *outp;
    if (sup_ != nullptr) {
      safety::ControllerHealth h;
      h.ok = state_ok_ && out.ok && !inject_failure;
      h.double_support = ctl_.status().contact[0] && ctl_.status().contact[1];
      // Load sharing (D-052; no force sensors): the WBC's last certified commanded normal forces.
      if (state_ok_ && out.ok && out.wrench.size() >= 2) {
        const double fl = std::max(0.0, out.wrench[0](2)), fr = std::max(0.0, out.wrench[1](2));
        if (fl + fr > 1e-6) support_fraction_ = std::min(fl, fr) / (fl + fr);
      }
      h.support_fraction = support_fraction_;
      h.viability_conflicts = state_ok_ ? out.viability_conflicts : 0;
      policyHealth(h);
      sup_->apply(now, obs, st_, h, cmd);
    }
    return out;
  }

  bool observationOk() const { return obs_ok_; }
  bool stateOk() const { return state_ok_; }
  long skippedTicks() const { return skipped_ticks_; }
  const common::RobotState& state() const { return st_; }

 private:
  void policyHealth(safety::ControllerHealth& h) {
    if constexpr (std::is_same_v<Controller, MpcWbcController>) {
      // A stale tick inside a bounded recovery (stop stepping, planner references; D-041) is reported as recovering.
      const bool stale = ctl_.status().stale_ticks > stale_prev_;
      stale_prev_ = ctl_.status().stale_ticks;
      h.recovering = state_ok_ && (ctl_.status().recovering || ctl_.status().contact_recovering);
      h.policy_stale = stale && !h.recovering;
      if (state_ok_) hold_margin_ = ctl_.status().hold_dcm_margin;  // keeps the last computed one while the state is unusable
      h.hold_dcm_margin = hold_margin_;  // capturability of a joint hold (D-052)
    } else {
      (void)h;
    }
  }

  Controller& ctl_;
  estimation::StateEstimator* kf_;
  safety::SafetySupervisor* sup_;
  common::RobotState st_;
  wbc::WbcOutput skipped_;
  bool obs_ok_ = true, state_ok_ = true;
  long skipped_ticks_ = 0, stale_prev_ = 0;
  double support_fraction_ = 0.5;
  double hold_margin_ = -1e9;
};

}  // namespace hc::controllers
