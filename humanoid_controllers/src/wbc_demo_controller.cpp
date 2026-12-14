#include "humanoid_controllers/wbc_demo_controller.hpp"

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/spatial/explog.hpp>

#include <cmath>
#include <numeric>
#include <stdexcept>

namespace hc::controllers {

namespace {
constexpr double kPi = 3.14159265358979323846;
// Cosine interpolation from a to b over duration D at elapsed time t, with its velocity and acceleration
// (feed-forward for the acceleration-level tasks).
struct Interp {
  Eigen::Vector3d p, v, a;
};
Interp interp(const Eigen::Vector3d& a, const Eigen::Vector3d& b, double t, double D) {
  const double s = std::clamp(t / D, 0.0, 1.0), in = t >= 0.0 && t <= D ? 1.0 : 0.0;
  Interp r;
  r.p = a + 0.5 * (1.0 - std::cos(kPi * s)) * (b - a);
  r.v = in * 0.5 * kPi / D * std::sin(kPi * s) * (b - a);
  r.a = in * 0.5 * kPi * kPi / (D * D) * std::cos(kPi * s) * (b - a);
  return r;
}
}  // namespace

Demo demoFromString(const std::string& s) {
  if (s == "stand") return Demo::Stand;
  if (s == "squat") return Demo::Squat;
  if (s == "shift_x") return Demo::ShiftForward;
  if (s == "shift_y") return Demo::ShiftLateral;
  if (s == "arms") return Demo::Arms;
  if (s == "single_leg") return Demo::SingleLeg;
  if (s == "step") return Demo::StepInPlace;
  throw std::invalid_argument("unknown demo " + s + " (stand | squat | shift_x | shift_y | arms | single_leg | step)");
}

const char* toString(Demo d) {
  switch (d) {
    case Demo::Stand: return "stand";
    case Demo::Squat: return "squat";
    case Demo::ShiftForward: return "shift_x";
    case Demo::ShiftLateral: return "shift_y";
    case Demo::Arms: return "arms";
    case Demo::SingleLeg: return "single_leg";
    case Demo::StepInPlace: return "step";
  }
  return "?";
}

WbcDemoController::WbcDemoController(const model::RobotModel& robot, const common::Config& c, Demo demo)
    : robot_(robot), demo_(demo), fk_(robot.model()) {
  wbc::WbcSettings s;
  const std::string mode = c.getString("wbc.mode");
  if (mode != "hierarchical" && mode != "weighted") throw std::invalid_argument("wbc.mode must be hierarchical or weighted");
  s.mode = mode == "weighted" ? wbc::WbcMode::Weighted : wbc::WbcMode::Hierarchical;
  s.backend = c.getString("wbc.backend");
  s.contact_kp = c.getDouble("wbc.contact_kp");
  s.contact_kd = c.getDouble("wbc.contact_kd");
  s.viability_horizon = c.getDouble("wbc.viability_horizon");
  s.max_joint_acceleration = c.getDouble("wbc.max_joint_acceleration");
  s.lex.epsilon = c.getDouble("wbc.epsilon", s.lex.epsilon);
  s.qp.tol = c.getDouble("wbc.qp_tol", s.qp.tol);
  s.qp.max_iter = c.getInt("wbc.qp_max_iter", s.qp.max_iter);
  s.qp.hpipm_mode = c.getInt("wbc.hpipm_mode", s.qp.hpipm_mode);
  s.lex.refine_max_iter = c.getInt("wbc.refine_max_iter", s.lex.refine_max_iter);
  s.lex.refine_tol = c.getDouble("wbc.refine_tol", s.qp.tol);  // default: the level QP's own tolerance
  s.continuity = c.getBool("wbc.continuity", s.continuity);  // D-054: regularization centred at the previous solution
  wbc_ = std::make_unique<wbc::WholeBodyController>(robot_, s);
  const auto& m = robot_.model();
  const char* sides[2] = {"left", "right"};
  for (int i = 0; i < 2; ++i) {
    wbc::ContactSpec cs;
    cs.name = std::string(sides[i]) + "_foot";
    cs.frame = std::string(sides[i]) + "_sole";
    cs.mu = c.getDouble("wbc.mu");
    wbc_->setContactActive(wbc_->addContact(cs), true);
  }
  auto setup = [&](wbc::Task& t, const std::string& key) {
    t.level = c.getInt("task." + key + ".level");
    t.weight.setConstant(c.getDouble("task." + key + ".weight"));
  };
  auto com = std::make_unique<wbc::ComTask>("com", c.getDouble("task.com.kp"), c.getDouble("task.com.kd"));
  setup(*com, "com");
  com_ = &dynamic_cast<wbc::ComTask&>(wbc_->addTask(std::move(com)));
  auto base = std::make_unique<wbc::FrameOrientationTask>("base_orientation", m, "pelvis", c.getDouble("task.base_orientation.kp"),
                                                          c.getDouble("task.base_orientation.kd"));
  setup(*base, "base_orientation");
  base_ = &dynamic_cast<wbc::FrameOrientationTask&>(wbc_->addTask(std::move(base)));
  auto am = std::make_unique<wbc::MomentumTask>("angular_momentum");  // damp the centroidal angular momentum
  setup(*am, "angular_momentum");
  am->weight.head<3>().setZero();  // linear momentum rows unused (the CoM task holds them)
  am->gain.tail<3>().setConstant(c.getDouble("task.angular_momentum.gain"));
  wbc_->addTask(std::move(am));
  for (int i = 0; i < 2; ++i) {
    const std::string sole = std::string(sides[i]) + "_sole";
    auto p = std::make_unique<wbc::FramePositionTask>(sole + "_position", m, sole, c.getDouble("task.swing_foot.kp"),
                                                      c.getDouble("task.swing_foot.kd"));
    setup(*p, "swing_foot");
    p->active = false;
    swing_pos_[i] = &dynamic_cast<wbc::FramePositionTask&>(wbc_->addTask(std::move(p)));
    auto o = std::make_unique<wbc::FrameOrientationTask>(sole + "_orientation", m, sole, c.getDouble("task.swing_foot.kp"),
                                                         c.getDouble("task.swing_foot.kd"));
    setup(*o, "swing_foot");
    o->active = false;
    swing_ori_[i] = &dynamic_cast<wbc::FrameOrientationTask&>(wbc_->addTask(std::move(o)));
    auto u = std::make_unique<wbc::WrenchTask>(std::string(sides[i]) + "_unload", i, 6);
    setup(*u, "unload");
    u->active = false;
    unload_[i] = &dynamic_cast<wbc::WrenchTask&>(wbc_->addTask(std::move(u)));
  }
  for (int j = 0; j < model::RobotModel::kNj; ++j) {
    const std::string& n = robot_.jointNames()[static_cast<std::size_t>(j)];
    if (n.find("shoulder") != std::string::npos || n.find("elbow") != std::string::npos || n.find("wrist") != std::string::npos)
      arm_joints_.push_back(j);
  }
  auto arms = std::make_unique<wbc::PostureTask>("arms", arm_joints_, c.getDouble("task.arms.kp"), c.getDouble("task.arms.kd"));
  setup(*arms, "arms");
  arms->active = true;  // holds the arms (moves them in the arm demo); without it the arms act as reaction masses
  arms_ = &dynamic_cast<wbc::PostureTask&>(wbc_->addTask(std::move(arms)));
  std::vector<int> all(model::RobotModel::kNj);
  std::iota(all.begin(), all.end(), 0);
  auto post = std::make_unique<wbc::PostureTask>("posture", all, c.getDouble("task.posture.kp"), c.getDouble("task.posture.kd"));
  setup(*post, "posture");
  posture_ = &dynamic_cast<wbc::PostureTask&>(wbc_->addTask(std::move(post)));
  auto tq = std::make_unique<wbc::TorqueTask>("torque", model::RobotModel::kNj);
  tq->level = c.getInt("task.torque.level");
  tq->weight.setConstant(c.getDouble("task.torque.weight"));
  wbc_->addTask(std::move(tq));
  // Torque continuity (D-054): tau = the last certified torque, normally at the lowest priority, where it only decides
  // what every task above leaves free (the hard constraints and higher levels are untouched). Weight 0: off (inactive).
  // Registered only with a positive weight: an inactive task still contributes zero rows to its level, which changes the
  // level's arithmetic (summation order) and therefore the bits of every solution.
  if (c.getDouble("task.torque_rate.weight", 0.0) > 0.0) {
    auto tr = std::make_unique<wbc::TorqueTask>("torque_rate", model::RobotModel::kNj);
    tr->level = c.getInt("task.torque_rate.level", 99);
    tr->weight.setConstant(c.getDouble("task.torque_rate.weight", 0.0));
    torque_rate_ = &dynamic_cast<wbc::TorqueTask&>(wbc_->addTask(std::move(tr)));
  }
  // Contact-wrench continuity (D-054): each active contact's wrench = its last certified wrench, at the level that decides
  // the internal force distribution (normally the lowest). Weight 0: off.
  for (int i = 0; i < 2 && c.getDouble("task.wrench_rate.weight", 0.0) > 0.0; ++i) {  // registered only if used (as above)
    auto wr = std::make_unique<wbc::WrenchTask>(std::string(i == 0 ? "left" : "right") + "_wrench_rate", i, 6);
    wr->level = c.getInt("task.wrench_rate.level", 99);
    wr->weight.setConstant(c.getDouble("task.wrench_rate.weight", 0.0));
    wrench_rate_[i] = &dynamic_cast<wbc::WrenchTask&>(wbc_->addTask(std::move(wr)));
  }
}

void WbcDemoController::initialize(const common::RobotState& state) {
  const auto& m = robot_.model();
  pinocchio::Data d(m);
  pinocchio::framesForwardKinematics(m, d, state.q);
  com0_ = pinocchio::centerOfMass(m, d, state.q);
  base_R0_ = d.oMf[m.getFrameId("pelvis")].rotation();
  for (int i = 0; i < 2; ++i) {
    const auto f = robot_.soleFrame(static_cast<model::Side>(i));
    foot0_[i] = d.oMf[f].translation();
    foot_R0_[i] = d.oMf[f].rotation();
  }
  q0_ = state.q.tail(model::RobotModel::kNj);
  arm_q0_.resize(static_cast<Eigen::Index>(arm_joints_.size()));
  for (std::size_t k = 0; k < arm_joints_.size(); ++k) arm_q0_(static_cast<Eigen::Index>(k)) = q0_(arm_joints_[k]);
  com_->c_ref = com0_;
  base_->R_ref = base_R0_;
  posture_->q_ref = q0_;
  arms_->q_ref = arm_q0_;
  last_tau_.setZero(model::RobotModel::kNj);
  phase_ = Phase::Stand;
  phase_t0_ = 0.0;
  swing_side_ = demo_ == Demo::SingleLeg || demo_ == Demo::StepInPlace ? 0 : -1;  // left foot swings first
  wbc_->prewarm(state.q, state.v);  // every contact pattern's workspaces (D-045)
}

double WbcDemoController::soleHeight(const common::RobotState& state, int side) {
  pinocchio::framesForwardKinematics(robot_.model(), fk_, state.q);
  return fk_.oMf[robot_.soleFrame(static_cast<model::Side>(side))].translation().z();
}

double WbcDemoController::groundHeight(const common::RobotState& state, int stance) { return soleHeight(state, stance); }

void WbcDemoController::setSupport(bool left, bool right) {
  const bool want[2] = {left, right};
  for (int i = 0; i < 2; ++i) {
    if (wbc_->contactActive(i) != want[i]) wbc_->setContactActive(i, want[i]);
    swing_pos_[i]->active = !want[i];
    swing_ori_[i]->active = !want[i];
    st_.contact[i] = want[i];
  }
}

void WbcDemoController::swingTo(int i, const Eigen::Vector3d& p, const Eigen::Vector3d& v, const Eigen::Vector3d& a) {
  swing_pos_[i]->p_ref = p;
  swing_pos_[i]->v_ref = v;
  swing_pos_[i]->a_ref = a;
  swing_ori_[i]->R_ref = foot_R0_[i];
}

void WbcDemoController::comTo(const Eigen::Vector3d& p, const Eigen::Vector3d& v, const Eigen::Vector3d& a) {
  com_->c_ref = p;
  com_->dc_ref = v;
  com_->ddc_ref = a;
}

void WbcDemoController::references(double t, const common::RobotState& state) {
  com_->dc_ref.setZero();
  com_->ddc_ref.setZero();
  if (!anchors_settled_ && t >= settle_time) {  // re-anchor the stance feet on their settled, loaded poses
    pinocchio::framesForwardKinematics(robot_.model(), fk_, state.q);
    for (int i = 0; i < 2; ++i)
      if (wbc_->contactActive(i)) wbc_->setContactActive(i, true, fk_.oMf[robot_.soleFrame(static_cast<model::Side>(i))]);
    anchors_settled_ = true;
  }
  const double tau = t - 1.0;  // demos start after 1 s of standing
  switch (demo_) {
    case Demo::Stand: st_.phase = "stand"; break;
    case Demo::Squat: {  // 8 cm squat, 4 s period: z = -0.04 (1 - cos w tau), with velocity/acceleration feed-forward
      st_.phase = "squat";
      const double w = 2 * kPi / 4.0, A = 0.04;
      if (tau > 0) {
        com_->c_ref = com0_ - Eigen::Vector3d(0, 0, A * (1 - std::cos(w * tau)));
        com_->dc_ref = -Eigen::Vector3d(0, 0, A * w * std::sin(w * tau));
        com_->ddc_ref = -Eigen::Vector3d(0, 0, A * w * w * std::cos(w * tau));
      }
      break;
    }
    case Demo::ShiftForward:
    case Demo::ShiftLateral: {  // forward 3 cm or lateral 7 cm, 4 s period, with feed-forward
      const bool fwd = demo_ == Demo::ShiftForward;
      st_.phase = fwd ? "shift_x" : "shift_y";
      const double w = 2 * kPi / 4.0, A = fwd ? 0.03 : 0.07;
      const Eigen::Vector3d dir = fwd ? Eigen::Vector3d::UnitX() : Eigen::Vector3d::UnitY();
      if (tau > 0) {
        com_->c_ref = com0_ + A * std::sin(w * tau) * dir;
        com_->dc_ref = A * w * std::cos(w * tau) * dir;
        com_->ddc_ref = -A * w * w * std::sin(w * tau) * dir;
      }
      break;
    }
    case Demo::Arms: {
      st_.phase = "arms";
      const double a = tau > 0 ? std::sin(2 * kPi * tau / 3.0) : 0.0, b = tau > 0 ? 0.5 * (1 - std::cos(2 * kPi * tau / 3.0)) : 0.0;
      for (std::size_t k = 0; k < arm_joints_.size(); ++k) {
        const std::string& n = robot_.jointNames()[static_cast<std::size_t>(arm_joints_[k])];
        const double sgn = n.find("left") != std::string::npos ? 1.0 : -1.0;
        double off = 0.0;
        if (n.find("shoulder_pitch") != std::string::npos) off = -0.8 * a * sgn;  // alternating arm swing
        if (n.find("shoulder_roll") != std::string::npos) off = 0.4 * b * sgn;    // abduct both
        if (n.find("elbow") != std::string::npos) off = 0.6 * b;
        arms_->q_ref(static_cast<Eigen::Index>(k)) = arm_q0_(static_cast<Eigen::Index>(k)) + off;
      }
      break;
    }
    case Demo::SingleLeg:
    case Demo::StepInPlace: {
      const bool step = demo_ == Demo::StepInPlace;
      const int sw = swing_side_, stance = 1 - sw;
      // Shift duration from linear-inverted-pendulum feasibility: a cosine shift of |D_c| over D peaks at
      // a = pi^2 |D_c| / (2 D^2); accelerating the CoM away from above a foot needs the CoP outboard of it,
      // available over the sole half-width Y only, so a <= omega^2 Y (omega^2 = g / z_c). 40 % margin.
      const double omega2 = 9.81 / com0_.z(), Ysole = wbc_->contact(0).half_y;
      const double shift_dist = (Eigen::Vector3d(foot0_[stance].x(), foot0_[stance].y(), com0_.z()) - shift_from_).head<2>().norm();
      const double d_shift_lip = std::sqrt(0.5 * kPi * kPi * shift_dist / (0.6 * omega2 * Ysole));
      const double d_shift = std::max(step ? 1.5 : 2.0, d_shift_lip), d_unload = step ? 0.3 : 0.5, d_lift = step ? 0.35 : 0.5, d_hold = step ? 0.1 : 4.0,
                   d_lower = step ? 0.35 : 0.6, lift = step ? 0.04 : 0.06;
      const double pt = t - phase_t0_;
      st_.step_count = step_count_;
      const Eigen::Vector3d over_stance(foot0_[stance].x(), foot0_[stance].y(), com0_.z());
      auto go = [&](Phase p) {
        phase_ = p;
        phase_t0_ = t;
      };
      switch (phase_) {
        case Phase::Stand:
          st_.phase = "stand";
          com_->c_ref = com0_;
          if (t >= 1.0) {
            shift_from_ = com_->c_ref;
            go(Phase::Shift);
          }
          break;
        case Phase::Shift:
          st_.phase = "shift";
          {
            const Interp c = interp(shift_from_, over_stance, pt, d_shift);
            comTo(c.p, c.v, c.a);
          }
          if (pt >= d_shift) {
            unload_[sw]->active = true;
            go(Phase::Unload);
          }
          break;
        case Phase::Unload: {  // drive the swing foot's wrench to zero (it is still in contact)
          st_.phase = "unload";
          com_->c_ref = over_stance;
          unload_[sw]->lambda_ref.setZero();
          if (pt >= d_unload) {
            unload_[sw]->active = false;
            setSupport(sw != 0, sw != 1);
            go(Phase::Lift);
          }
          break;
        }
        case Phase::Lift:
          st_.phase = "lift";
          {
            const Interp f = interp(foot0_[sw], foot0_[sw] + Eigen::Vector3d(0, 0, lift), pt, d_lift);
            swingTo(sw, f.p, f.v, f.a);
          }
          if (pt >= d_lift) go(Phase::Hold);
          break;
        case Phase::Hold:
          st_.phase = step ? "swing" : "single_leg_balance";
          swingTo(sw, foot0_[sw] + Eigen::Vector3d(0, 0, lift), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
          if (pt >= d_hold) go(Phase::Lower);
          break;
        case Phase::Lower: {
          st_.phase = "lower";
          const double z_ground = groundHeight(state, stance);
          const Eigen::Vector3d top = foot0_[sw] + Eigen::Vector3d(0, 0, lift);
          const Eigen::Vector3d bottom(foot0_[sw].x(), foot0_[sw].y(), z_ground - 0.002);  // 2 mm into the floor
          {
            const Interp f = interp(top, bottom, pt, d_lower);
            swingTo(sw, f.p, f.v, f.a);
          }
          if (pt >= d_lower) go(Phase::Settle);
          break;
        }
        case Phase::Settle: {
          // Touchdown from kinematics only (no foot force sensors on the G1): the swing sole within 1.5 mm of
          // the stance sole's height for two consecutive ticks (flat ground). 1.5 mm exceeds the plant's
          // load-dependent contact penetration difference (~1 mm, D-030) and is below a hovering foot.
          st_.phase = "touchdown";
          const double z_ground = groundHeight(state, stance);
          swingTo(sw, Eigen::Vector3d(foot0_[sw].x(), foot0_[sw].y(), z_ground - 0.002), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
          const double h = soleHeight(state, sw) - z_ground;
          touch_ticks_ = h <= 0.0015 ? touch_ticks_ + 1 : 0;
          if (pt >= 0.5) st_.touchdown_late = true;
          if (touch_ticks_ >= 2) {
            touch_ticks_ = 0;
            // Foothold on flat ground: measured x, y and yaw; height of the ground; sole flat (D-030).
            pinocchio::framesForwardKinematics(robot_.model(), fk_, state.q);
            const pinocchio::SE3& X = fk_.oMf[robot_.soleFrame(static_cast<model::Side>(sw))];
            const double yaw = std::atan2(X.rotation()(1, 0), X.rotation()(0, 0));
            const pinocchio::SE3 foothold(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix(),
                                          Eigen::Vector3d(X.translation().x(), X.translation().y(), z_ground));
            wbc_->setContactActive(sw, true, foothold);
            setSupport(true, true);
            ++step_count_;
            shift_from_ = com_->c_ref;
            if (step) {
              swing_side_ = stance;  // next step with the other foot
              go(Phase::Shift);
            } else {
              go(Phase::ShiftBack);
            }
          }
          break;
        }
        case Phase::ShiftBack:
          st_.phase = "shift_back";
          {
            const Interp c = interp(shift_from_, com0_, pt, 2.0);
            comTo(c.p, c.v, c.a);
          }
          if (pt >= 2.0) go(Phase::Done);
          break;
        case Phase::Done:
          st_.phase = "done";
          com_->c_ref = com0_;
          break;
      }
      st_.swing_ref = sw >= 0 ? swing_pos_[sw]->p_ref : Eigen::Vector3d::Zero();
      break;
    }
  }
}

const wbc::WbcOutput& WbcDemoController::update(double t, const common::RobotState& state, common::MotorCommand& cmd) {
  // Guard (review finding 3): an invalid state never reaches Pinocchio or the WBC (a controller failure).
  const bool state_ok = common::stateUsable(state, robot_.model().nq, robot_.model().nv);
  if (state_ok) references(t, state);
  confidence_.update(last_t_ >= 0.0 ? t - last_t_ : 0.0, {st_.contact[0], st_.contact[1]}, {1.0, 1.0});
  last_t_ = t;
  if (torque_rate_ != nullptr && have_last_) torque_rate_->tau_ref = last_tau_;  // D-054: continuity w.r.t. the last certified torque
  else if (torque_rate_ != nullptr) torque_rate_->tau_ref.setZero();
  for (int i = 0; i < 2; ++i)  // D-054: wrench continuity (a newly active contact starts from zero load)
    if (wrench_rate_[i] != nullptr) wrench_rate_[i]->lambda_ref = have_last_wrench_ ? last_wrench_[static_cast<std::size_t>(i)] : Eigen::Matrix<double, 6, 1>::Zero();
  const wbc::WbcOutput& out = state_ok ? wbc_->solve(state.q, state.v, t) : wbc_->refuse("invalid state");
  const int nj = model::RobotModel::kNj;
  if (cmd.tau_ff.size() != nj) cmd.resize(nj);
  st_.wbc_ok = out.ok;
  st_.fallback = false;
  if (out.ok) {
    cmd.tau_ff = out.tau;
    cmd.kp.setZero();
    cmd.kd.setZero();
    last_tau_ = out.tau;
    have_last_ = true;
    for (int i = 0; i < 2; ++i) last_wrench_[static_cast<std::size_t>(i)] = out.wrench[static_cast<std::size_t>(i)];
    have_last_wrench_ = true;
    st_.reused = 0;
  } else {
    ++st_.wbc_failures;
    if (have_last_ && (st_.reused < max_reuse || !own_fallback)) {  // reuse of the last valid torque (bounded if own fallback)
      cmd.tau_ff = last_tau_;
      ++st_.reused;
    } else {  // fallback: joint PD hold of the initial posture
      cmd.tau_ff.setZero();
      cmd.q_des = q0_;
      cmd.dq_des.setZero();
      cmd.kp.setConstant(kp_hold_);
      cmd.kd.setConstant(kd_hold_);
      st_.fallback = true;
      ++st_.fallback_ticks;
    }
  }
  if (!st_.fallback && state_ok) {  // pure torque: q_des/dq_des are unused (kp = kd = 0); report the current state
    cmd.q_des = state.q.tail(nj);
    cmd.dq_des.setZero();
  }
  st_.com_ref = com_->c_ref;
  if (state_ok) st_.com = wbc_->state().data->com[0];
  st_.orientation_error = base_->error.norm();
  if (state_ok && swing_side_ >= 0) st_.swing = wbc_->state().data->oMf[robot_.soleFrame(static_cast<model::Side>(swing_side_))].translation();
  return out;
}

}  // namespace hc::controllers
