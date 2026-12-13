#include "humanoid_planning/gait_planner.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <limits>

namespace hc::planning {

namespace {

double yawOf(const Eigen::Matrix3d& R) { return std::atan2(R(1, 0), R(0, 0)); }
double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
Eigen::Matrix2d rot2(double yaw) {
  Eigen::Matrix2d R;
  R << std::cos(yaw), -std::sin(yaw), std::sin(yaw), std::cos(yaw);
  return R;
}
// Flat pose at (x, y, z) with heading yaw.
pinocchio::SE3 flatPose(double x, double y, double z, double yaw) {
  return pinocchio::SE3(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix(), Eigen::Vector3d(x, y, z));
}
// Cosine blend s(phi) = (1 - cos(pi phi)) / 2 with its derivatives w.r.t. time for a duration T.
struct Blend {
  double s, ds, dds;
};
Blend blend(double phi, double T) {
  phi = std::clamp(phi, 0.0, 1.0);
  return {0.5 * (1.0 - std::cos(M_PI * phi)), 0.5 * M_PI * std::sin(M_PI * phi) / T, 0.5 * M_PI * M_PI * std::cos(M_PI * phi) / (T * T)};
}

constexpr double kHoldEps = 1e-6;  // a held clock sits this far before the end of the swing (foot still in swing)

}  // namespace

GaitPlanner::GaitPlanner(GaitSettings settings) : s_(settings) {
  for (auto& o : offset_xy_) o.setZero();
}

void GaitPlanner::reset(double t, const pinocchio::SE3& left_sole, const pinocchio::SE3& right_sole, const Eigen::Vector3d& com) {
  offset_ = t;
  t_last_ = t;
  foothold_[0] = flatPose(left_sole.translation().x(), left_sole.translation().y(), left_sole.translation().z(), yawOf(left_sole.rotation()));
  foothold_[1] = flatPose(right_sole.translation().x(), right_sole.translation().y(), right_sole.translation().z(), yawOf(right_sole.rotation()));
  stance_ = {true, true};
  step_ = completed_ = 0;
  stepping_ = holding_ = false;
  mode_ = GaitMode::Stand;
  last_step_ = std::numeric_limits<int>::max();
  // Heading frame: mean foot yaw. Nominal geometry relative to the feet midpoint, in the heading frame.
  yaw0_ = wrap(yawOf(foothold_[0].rotation()) + 0.5 * wrap(yawOf(foothold_[1].rotation()) - yawOf(foothold_[0].rotation())));
  const Eigen::Vector2d mid = 0.5 * (foothold_[0].translation().head<2>() + foothold_[1].translation().head<2>());
  const Eigen::Matrix2d RT = rot2(yaw0_).transpose();
  for (int i = 0; i < 2; ++i) offset_xy_[i] = RT * (foothold_[static_cast<std::size_t>(i)].translation().head<2>() - mid);
  com_offset_xy_ = RT * (com.head<2>() - mid);
  com_height_ = com.z() - 0.5 * (foothold_[0].translation().z() + foothold_[1].translation().z());
  com0_ = com;
}

// Step s (>= step_) as it will be executed from the current state: lift-off pose and planned foothold.
// Steps before s are applied to a local copy of the footholds (the plan of a step depends on the stance
// foot's foothold, which may itself be a planned one). Pure: no member is modified.
GaitPlanner::Step GaitPlanner::plannedStep(int s) const {
  std::array<pinocchio::SE3, 2> fh = foothold_;
  Step st;
  for (int k = step_; k <= s; ++k) {
    st.side = k % 2;  // left on even steps
    st.tau_lift = tau_walk0_ + static_cast<double>(k - s0_) * cycle();
    if (k == step_ && !stance_[static_cast<std::size_t>(st.side)]) {
      st.from = current_.from;  // the step in progress: committed at lift-off
      st.to = current_.to;
    } else {
      const int i = st.side, j = 1 - st.side;
      st.from = fh[static_cast<std::size_t>(i)];
      if (mode_ == GaitMode::Walk) {
        // Foothold relative to the stance foot: nominal stance geometry rotated to the new heading, plus the
        // commanded displacement over one cycle (steady state: each foot moves 2 v cycle per step, the feet
        // midpoint v cycle per cycle). The stride beyond nominal is clamped to max_step.
        const pinocchio::SE3& sj = fh[static_cast<std::size_t>(j)];
        const double yaw_j = yawOf(sj.rotation());
        const double yaw_new = wrap(yaw_j + cmd_(2) * cycle());
        Eigen::Vector2d stride = rot2(yaw_new) * (cmd_.head<2>() * cycle());
        if (stride.norm() > s_.max_step) stride *= s_.max_step / stride.norm();
        const Eigen::Vector2d p = sj.translation().head<2>() + rot2(yaw_new) * (offset_xy_[i] - offset_xy_[j]) + stride;
        st.to = flatPose(p.x(), p.y(), sj.translation().z(), yaw_new);
      } else {  // StepInPlace (and the last step of a stop): land where the foot was
        st.to = st.from;
      }
    }
    fh[static_cast<std::size_t>(st.side)] = st.to;
  }
  return st;
}

GaitEvents GaitPlanner::update(double t, const std::array<bool, 2>& touchdown, const std::array<pinocchio::SE3, 2>& sole) {
  GaitEvents ev;
  t_last_ = t;
  double tau = t - offset_;
  // Mode requests.
  constexpr int kNoLast = std::numeric_limits<int>::max();
  if (requested_mode_ == GaitMode::Stand) {
    if (stepping_ && last_step_ == kNoLast) last_step_ = (!stance_[0] || !stance_[1]) ? step_ : step_ - 1;  // finish the step in progress
  } else if (!stepping_) {
    mode_ = requested_mode_;
    stepping_ = true;
    s0_ = step_;
    tau_walk0_ = std::max(tau + s_.t_double, s_.t_start);
    last_step_ = kNoLast;
  } else {
    last_step_ = kNoLast;                                  // a pending stop is cancelled
    if (stance_[0] && stance_[1]) mode_ = requested_mode_;  // Walk <-> StepInPlace between steps
  }

  const bool swinging = !stance_[0] || !stance_[1];
  if (swinging) {
    const int i = current_.side;
    const double tau_td = current_.tau_lift + s_.t_swing;
    const double phase = (tau - current_.tau_lift) / s_.t_swing;
    if (touchdown[static_cast<std::size_t>(i)] && phase >= s_.touchdown_window) {
      // Accepted touchdown: measured x, y and yaw; height of the ground (the stance foot's, flat terrain).
      const pinocchio::SE3& X = sole[static_cast<std::size_t>(i)];
      const double z_ground = foothold_[static_cast<std::size_t>(1 - i)].translation().z();
      foothold_[static_cast<std::size_t>(i)] = flatPose(X.translation().x(), X.translation().y(), z_ground, yawOf(X.rotation()));
      stance_[static_cast<std::size_t>(i)] = true;
      offset_ = t - tau_td;  // double support starts now (early: the clock jumps; late: the hold ends)
      tau = tau_td;
      holding_ = false;
      ++step_;
      ++completed_;
      ev.touchdown[i] = true;
      if (step_ > last_step_) {  // stop requested: this was the last step
        stepping_ = false;
        mode_ = GaitMode::Stand;
      }
    } else if (phase >= 1.0 - kHoldEps) {
      // Late: hold the clock just before the end of the swing; the swing target keeps the foot descending.
      if (!holding_) {
        holding_ = true;
        hold_since_ = t;
      }
      offset_ = t - (tau_td - kHoldEps);
      tau = tau_td - kHoldEps;
      if (t - hold_since_ > s_.max_late) ev.late_touchdown_timeout = true;
    }
  } else if (stepping_ && step_ <= last_step_) {
    const double tau_lift = tau_walk0_ + static_cast<double>(step_ - s0_) * cycle();
    if (tau >= tau_lift) {
      current_ = plannedStep(step_);
      current_.tau_lift = tau_lift;
      stance_[static_cast<std::size_t>(current_.side)] = false;
      ev.liftoff[current_.side] = true;
    }
  } else if (stepping_ && step_ > last_step_) {
    stepping_ = false;
    mode_ = GaitMode::Stand;
  }
  return ev;
}

PlanSample GaitPlanner::sample(double t) const {
  PlanSample out;
  const double tau = t - offset_;
  std::array<pinocchio::SE3, 2> fh = foothold_;
  // Which step covers tau, and the footholds after all planned steps completed before tau.
  int swing_step = -1;
  double phase = 0.0;
  if (stepping_ && tau >= tau_walk0_) {
    const int k = static_cast<int>(std::floor((tau - tau_walk0_) / cycle()));
    const int s = s0_ + k;
    const double r = tau - tau_walk0_ - static_cast<double>(k) * cycle();
    const int last_done = std::min(r < s_.t_swing ? s - 1 : s, last_step_);
    for (int q = step_; q <= last_done; ++q) {
      const Step st = plannedStep(q);
      fh[static_cast<std::size_t>(st.side)] = st.to;
    }
    if (r < s_.t_swing && s <= last_step_ && s >= step_) {
      swing_step = s;
      phase = r / s_.t_swing;
    }
  }
  for (int i = 0; i < 2; ++i) {
    FootPlan& f = out.foot[static_cast<std::size_t>(i)];
    f.stance = true;
    f.foothold = fh[static_cast<std::size_t>(i)];
    f.pose = f.foothold;
  }
  // Feet midpoint and heading (a swinging foot counts by its progress along the swing).
  Eigen::Vector2d mid = 0.5 * (fh[0].translation().head<2>() + fh[1].translation().head<2>());
  Eigen::Vector2d mid_vel = Eigen::Vector2d::Zero();
  double yaw = wrap(yawOf(fh[0].rotation()) + 0.5 * wrap(yawOf(fh[1].rotation()) - yawOf(fh[0].rotation())));
  double yaw_rate = 0.0;
  if (swing_step >= 0) {
    const Step st = plannedStep(swing_step);
    const int i = st.side;
    FootPlan& f = out.foot[static_cast<std::size_t>(i)];
    f.stance = false;
    f.phase = phase;
    f.foothold = st.to;
    const Blend b = blend(phase, s_.t_swing);
    const Eigen::Vector3d A = st.from.translation(), B = st.to.translation();
    const Eigen::Vector3d d(B.x() - A.x(), B.y() - A.y(), B.z() - s_.touchdown_depth - A.z());
    const double sn = std::sin(M_PI * phase), cs = std::cos(M_PI * phase), w = M_PI / s_.t_swing;
    Eigen::Vector3d p = A + d * b.s;
    p.z() += s_.step_height * sn;
    f.vel = d * b.ds;
    f.vel.z() += s_.step_height * w * cs;
    f.acc = d * b.dds;
    f.acc.z() -= s_.step_height * w * w * sn;
    const double ya = yawOf(st.from.rotation()), dyaw = wrap(yawOf(st.to.rotation()) - ya);
    f.pose = flatPose(p.x(), p.y(), p.z(), wrap(ya + dyaw * b.s));
    // The swinging foot enters the midpoint and heading by its horizontal progress.
    const Eigen::Vector2d fi = A.head<2>() + (B.head<2>() - A.head<2>()) * b.s;
    mid = 0.5 * (fi + fh[static_cast<std::size_t>(1 - i)].translation().head<2>());
    mid_vel = 0.5 * (B.head<2>() - A.head<2>()) * b.ds;
    const double yi = ya + dyaw * b.s, yj = yawOf(fh[static_cast<std::size_t>(1 - i)].rotation());
    yaw = wrap(yj + 0.5 * wrap(yi - yj));
    yaw_rate = 0.5 * dyaw * b.ds;
  }
  // CoM reference: feet midpoint + standing offset (heading frame) + sway toward the stance foot.
  const Eigen::Matrix2d R = rot2(yaw);
  Eigen::Vector2d c = mid + R * com_offset_xy_, cv = mid_vel;
  if (s_.com_sway > 0.0 && stepping_) {
    // Sway target per step: the stance foot's offset from the midpoint; blended across each double support.
    auto swayOf = [&](int s) -> Eigen::Vector2d {
      if (s > last_step_ || s < step_) return Eigen::Vector2d::Zero();
      const Step st = plannedStep(s);
      const Eigen::Vector2d stance_xy = (s == step_ ? foothold_ : fh)[static_cast<std::size_t>(1 - st.side)].translation().head<2>();
      const Eigen::Vector2d m2 = 0.5 * (stance_xy + st.from.translation().head<2>());
      return s_.com_sway * (stance_xy - m2);
    };
    if (swing_step >= 0) {
      c += swayOf(swing_step);
    } else if (tau >= tau_walk0_ - s_.t_double) {
      // In the double support before step s_next: blend from the previous step's sway to the next one's.
      const int k = static_cast<int>(std::floor((tau - tau_walk0_ + s_.t_double) / cycle()));
      const int s_next = s0_ + k;
      const double tau_lift = tau_walk0_ + static_cast<double>(k) * cycle();
      const double ph = (tau - (tau_lift - s_.t_double)) / s_.t_double;
      const Blend b = blend(ph, s_.t_double);
      const Eigen::Vector2d from = s_next > s0_ ? swayOf(s_next - 1) : Eigen::Vector2d::Zero();
      const Eigen::Vector2d to = swayOf(s_next);
      c += from + (to - from) * b.s;
      cv += (to - from) * b.ds;
    }
  }
  const double z = 0.5 * (out.foot[0].foothold.translation().z() + out.foot[1].foothold.translation().z()) + com_height_;
  out.com << c.x(), c.y(), z;
  out.com_vel << cv.x(), cv.y(), 0.0;
  out.yaw = yaw;
  out.yaw_rate = yaw_rate;
  // Time to each stance foot's next lift-off.
  if (stepping_) {
    for (int q = std::max(step_, 0); q <= std::min(last_step_, step_ + 2); ++q) {
      const int side = q % 2;
      const double tl = tau_walk0_ + static_cast<double>(q - s0_) * cycle();
      if (tl >= tau && out.time_to_liftoff[side] > 1e8 && out.foot[static_cast<std::size_t>(side)].stance)
        out.time_to_liftoff[side] = tl - tau;
    }
  }
  return out;
}

}  // namespace hc::planning
