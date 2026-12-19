#include "humanoid_hw/handover.hpp"

#include <algorithm>
#include <stdexcept>

namespace hc::hw {

const char* handoverName(HandoverPhase p) {
  switch (p) {
    case HandoverPhase::Posture: return "posture";
    case HandoverPhase::Shadow: return "shadow";
    case HandoverPhase::Ready: return "ready";
    case HandoverPhase::Blend: return "blend";
    case HandoverPhase::Reverting: return "reverting";
    case HandoverPhase::Controller: return "controller";
    case HandoverPhase::Damping: return "damping";
    case HandoverPhase::Ended: return "ended";
  }
  return "?";
}

HandoverSession::HandoverSession(HandoverSettings s) : s_(s) {
  if (!(s_.shadow_s > 0.0 && s_.blend_s > 0.0 && s_.revert_s > 0.0)) throw std::invalid_argument("handover: times must be positive");
}

double HandoverSession::tick(double t, const HandoverInputs& in) {
  initialize_now_ = false;
  if (phase_ == HandoverPhase::Controller) return 1.0;
  if (phase_ == HandoverPhase::Ended) return 0.0;
  if (phase_ == HandoverPhase::Damping) {
    if (in.posture_ended) phase_ = HandoverPhase::Ended;
    return 0.0;
  }
  if (in.posture_fault) {  // the posture stage's own reaction, from any phase before Controller
    phase_ = HandoverPhase::Damping;
    reason_ = "the posture stage reported a fault";
    w_ = 0.0;
    return 0.0;
  }
  const bool controller = in.estimator_ok && in.controller_ok;
  const bool ready = in.posture_settled && in.start_ok && controller && in.feet_loaded;
  reason_ = !in.posture_settled ? "the posture is not settled" : !in.start_ok ? "the start conditions do not hold"
            : !in.estimator_ok   ? "the estimator is not ready"
            : !in.controller_ok  ? "the controller is not ready"
            : !in.feet_loaded    ? "the feet do not carry 50 to 90 % of the weight (estimated)"
                                 : "";
  switch (phase_) {
    case HandoverPhase::Posture:
      if (in.ground && in.posture_settled) phase_ = HandoverPhase::Shadow, t_phase_ = t, t_ok_ = -1.0, initialize_now_ = true;
      return 0.0;
    case HandoverPhase::Shadow:
      if (!ready) {
        t_ok_ = -1.0;
        return 0.0;
      }
      if (t_ok_ < 0.0) t_ok_ = t;
      if (t - t_ok_ >= s_.shadow_s) phase_ = HandoverPhase::Ready;
      return 0.0;
    case HandoverPhase::Ready:
      if (!ready) {
        phase_ = HandoverPhase::Shadow;
        t_ok_ = -1.0;
        return 0.0;
      }
      if (in.handover) phase_ = HandoverPhase::Blend, t_phase_ = t, w_ = 0.0;
      return 0.0;
    case HandoverPhase::Blend: {
      if (!controller) {  // back to the posture stage from wherever the blend is, linearly
        phase_ = HandoverPhase::Reverting;
        t_phase_ = t;
        w_from_ = w_;
        ++reverts_;
        reason_ = !in.estimator_ok ? "the estimator failed during the blend" : "the controller failed during the blend";
        return w_;
      }
      const double a = std::min(1.0, (t - t_phase_) / s_.blend_s);
      w_ = a * a * (3.0 - 2.0 * a);
      if (a >= 1.0) phase_ = HandoverPhase::Controller, w_ = 1.0;
      return w_;
    }
    case HandoverPhase::Reverting: {
      w_ = std::max(0.0, w_from_ * (1.0 - (t - t_phase_) / s_.revert_s));
      if (w_ <= 0.0) phase_ = HandoverPhase::Shadow, t_ok_ = -1.0;
      return w_;
    }
    default:
      return 0.0;
  }
}

}  // namespace hc::hw
