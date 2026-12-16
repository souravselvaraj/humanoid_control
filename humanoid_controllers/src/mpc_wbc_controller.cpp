#include "humanoid_controllers/mpc_wbc_controller.hpp"

#include "humanoid_controllers/wrench_allocation.hpp"

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/spatial/explog.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <string>

#include <pthread.h>
#include <sched.h>
#include <utility>

namespace hc::controllers {

namespace {

mpc::MpcSettings mpcSettings(const common::Config& c) {
  mpc::MpcSettings s;
  s.ocp.N = c.getInt("mpc.horizon");
  s.ocp.dt = c.getDouble("mpc.dt");
  s.ocp.mu = c.getDouble("mpc.mu");
  s.iterations = c.getInt("mpc.iterations");
  s.cold_start_iterations = c.getInt("mpc.cold_start_iterations");
  s.policy_validity = c.getDouble("mpc.policy_validity");
  // Cost tolerances (weight 1/sigma^2, physical units; defaults: CentroidalSettings).
  s.ocp.sigma_hlin = c.getDouble("mpc.sigma_hlin", s.ocp.sigma_hlin);
  s.ocp.sigma_hang = c.getDouble("mpc.sigma_hang", s.ocp.sigma_hang);
  s.ocp.sigma_pos = c.getDouble("mpc.sigma_pos", s.ocp.sigma_pos);
  s.ocp.integrator = mpc::integratorFromString(c.getString("mpc.integrator", mpc::toString(s.ocp.integrator)));  // D-066
  s.ocp.track_com = c.getBool("mpc.track_com", s.ocp.track_com);  // D-060
  s.foothold_input_reference = c.getBool("mpc.foothold_input_reference", s.foothold_input_reference);  // D-060
  s.ocp.sigma_ori = c.getDouble("mpc.sigma_ori", s.ocp.sigma_ori);
  s.ocp.sigma_joint = c.getDouble("mpc.sigma_joint", s.ocp.sigma_joint);
  s.ocp.sigma_force = c.getDouble("mpc.sigma_force", s.ocp.sigma_force);
  s.ocp.sigma_torque = c.getDouble("mpc.sigma_torque", s.ocp.sigma_torque);
  s.ocp.sigma_jvel = c.getDouble("mpc.sigma_jvel", s.ocp.sigma_jvel);
  s.ocp.terminal_factor = c.getDouble("mpc.terminal_factor", s.ocp.terminal_factor);
  s.iterations_after_reject = c.getInt("mpc.iterations_after_reject", s.iterations);
  s.qp_warm_start = c.getBool("mpc.qp_warm_start", s.qp_warm_start);  // D-059
  s.qp_warm_mu_shifted = c.getDouble("mpc.qp_warm_mu_shifted", s.qp_warm_mu_shifted);
  s.qp_warm_mu_next = c.getDouble("mpc.qp_warm_mu_next", s.qp_warm_mu_next);
  if (!(s.qp_warm_mu_shifted > 0.0) || !(s.qp_warm_mu_next > 0.0)) throw std::invalid_argument("mpc.qp_warm_mu_* must be > 0");
  s.adaptive_iterations = c.getInt("mpc.adaptive_iterations", s.adaptive_iterations);  // D-052 (0: RTI baseline)
  if (c.has("mpc.adaptive_budget_us"))  // D-053: the budget counted from inside the solve is replaced by an end-to-end deadline
    throw std::invalid_argument("mpc.adaptive_budget_us was replaced by mpc.adaptive_deadline_us (from the request) and mpc.adaptive_margin_us");
  s.adaptive_deadline_us = c.getDouble("mpc.adaptive_deadline_us", 1e6 * c.getDouble("mpc.policy_delay", 0.02));
  s.adaptive_margin_us = c.getDouble("mpc.adaptive_margin_us", s.adaptive_margin_us);
  s.adaptive_cost_factor = c.getDouble("mpc.adaptive_cost_factor", s.adaptive_cost_factor);
  // Stage-parallel evaluation (D-053): pool participants (1: serial), helper CPUs "a,b,c" (threads - 1 of them, or none).
  s.threads = c.getInt("mpc.threads", s.threads);
  s.pool_spin_us = c.getDouble("mpc.pool_spin_us", s.pool_spin_us);
  s.pool_hold = c.getBool("mpc.pool_hold", s.pool_hold);

  const std::string cpus = c.getString("mpc.thread_cpus", "");
  for (std::size_t a = 0; a < cpus.size();) {
    const std::size_t b = std::min(cpus.find(',', a), cpus.size());
    if (b > a) s.thread_cpus.push_back(std::stoi(cpus.substr(a, b - a)));
    a = b + 1;
  }

  s.unload_time = c.getDouble("gait.unload_time");
  s.lip_input_reference = c.getBool("gait.lip_reference", true);
  // Publication gate (D-041): defect thresholds per group [m/s, m^2/s, m, rad, rad]; initial-state tolerance.
  s.gate.defect_hlin = c.getDouble("gate.defect_hlin", s.gate.defect_hlin);
  s.gate.defect_hang = c.getDouble("gate.defect_hang", s.gate.defect_hang);
  s.gate.defect_pos = c.getDouble("gate.defect_pos", s.gate.defect_pos);
  s.gate.defect_ori = c.getDouble("gate.defect_ori", s.gate.defect_ori);
  s.gate.defect_joint = c.getDouble("gate.defect_joint", s.gate.defect_joint);
  s.gate.initial_state = c.getDouble("gate.initial_state", s.gate.initial_state);
  s.gate.tail_factor = c.getDouble("gate.tail_factor", s.gate.tail_factor);
  s.gate.check_defects = c.getBool("gate.check_defects", s.gate.check_defects);
  return s;
}

planning::GaitSettings gaitSettings(const common::Config& c) {
  planning::GaitSettings g;
  g.t_start = c.getDouble("gait.t_start");
  g.t_swing = c.getDouble("gait.t_swing");
  g.t_double = c.getDouble("gait.t_double");
  g.step_height = c.getDouble("gait.step_height");
  g.touchdown_depth = c.getDouble("gait.touchdown_depth");
  g.touchdown_window = c.getDouble("gait.touchdown_window");
  g.max_late = c.getDouble("gait.max_late");
  g.max_step = c.getDouble("gait.max_step");
  g.com_sway = c.getDouble("gait.com_sway");
  g.lip_reference = c.getBool("gait.lip_reference", g.lip_reference);
  g.preview_steps = c.getInt("gait.preview_steps", g.preview_steps);
  g.responsive_footholds = c.getBool("gait.responsive_footholds", g.responsive_footholds);  // D-063
  g.foothold_cop_x = c.getDouble("gait.foothold_cop_x", g.foothold_cop_x);
  g.foothold_cop_y = c.getDouble("gait.foothold_cop_y", g.foothold_cop_y);
  g.foothold_max_shift = c.getDouble("gait.foothold_max_shift", g.foothold_max_shift);
  g.foothold_min_width = c.getDouble("gait.foothold_min_width", g.foothold_min_width);
  g.foothold_max_width = c.getDouble("gait.foothold_max_width", g.foothold_max_width);
  g.foothold_rate = c.getDouble("gait.foothold_rate", g.foothold_rate);
  g.foothold_lock_phase = c.getDouble("gait.foothold_lock_phase", g.foothold_lock_phase);
  return g;
}

}  // namespace

MpcWbcController::MpcWbcController(const model::RobotModel& robot, const common::Config& c, const Eigen::VectorXd& q_nominal)
    : robot_(robot), fk_(robot.model()), planner_(gaitSettings(c)), sampler_(robot) {
  // ---- WBC (same construction and keys as the WBC demonstrations) --------------------------------------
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
    cs.frame = std::string(sides[i]) + "_sole";  // = RobotModel::soleFrame, the MPC's wrench points (test_mpc)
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
  auto am = std::make_unique<wbc::MomentumTask>("angular_momentum");
  setup(*am, "angular_momentum");
  am->weight.head<3>().setZero();  // linear momentum: the CoM task
  am->gain.tail<3>().setConstant(c.getDouble("task.angular_momentum.gain"));
  am_ = &dynamic_cast<wbc::MomentumTask&>(wbc_->addTask(std::move(am)));
  for (int i = 0; i < 2; ++i) {
    const std::string sole = std::string(sides[i]) + "_sole";
    auto p = std::make_unique<wbc::FramePositionTask>(sole + "_position", m, sole, c.getDouble("task.swing_foot.kp"),
                                                      c.getDouble("task.swing_foot.kd"));
    setup(*p, "swing_foot");
    p->active = false;
    swing_pos_[static_cast<std::size_t>(i)] = &dynamic_cast<wbc::FramePositionTask&>(wbc_->addTask(std::move(p)));
    auto o = std::make_unique<wbc::FrameOrientationTask>(sole + "_orientation", m, sole, c.getDouble("task.swing_foot.kp"),
                                                         c.getDouble("task.swing_foot.kd"));
    setup(*o, "swing_foot");
    o->active = false;
    swing_ori_[static_cast<std::size_t>(i)] = &dynamic_cast<wbc::FrameOrientationTask&>(wbc_->addTask(std::move(o)));
    auto w = std::make_unique<wbc::WrenchTask>(std::string(sides[i]) + "_wrench", i, 6);
    setup(*w, "wrench");
    w->active = false;
    wrench_[static_cast<std::size_t>(i)] = &dynamic_cast<wbc::WrenchTask&>(wbc_->addTask(std::move(w)));
    wrench_weight_[static_cast<std::size_t>(i)] = wrench_[static_cast<std::size_t>(i)]->weight;
    auto u = std::make_unique<wbc::WrenchTask>(std::string(sides[i]) + "_unload", i, 6);
    setup(*u, "unload");
    u->active = false;
    unload_[static_cast<std::size_t>(i)] = &dynamic_cast<wbc::WrenchTask&>(wbc_->addTask(std::move(u)));
  }
  {  // joint-limit recovery (D-051; soft, weighted per row only where needed; weight 0 disables it)
    auto jr = std::make_unique<wbc::JointLimitRecoveryTask>(
        "joint_recovery", robot_.limits().q_min, robot_.limits().q_max, c.getDouble("task.joint_recovery.kp", 400.0),
        c.getDouble("task.joint_recovery.kd", 40.0), c.getDouble("task.joint_recovery.brake_acc", 50.0),
        c.getDouble("task.joint_recovery.max_acc", c.getDouble("wbc.max_joint_acceleration", 1000.0)), c.getDouble("task.joint_recovery.weight", 0.0));  // off by default: D-051
    jr->level = c.getInt("task.joint_recovery.level", 2);
    jr->active = jr->w_active > 0.0;  // off (weight 0): no rows at all (zero-weight rows still cost QP time)
    joint_recovery_ = &dynamic_cast<wbc::JointLimitRecoveryTask&>(wbc_->addTask(std::move(jr)));
    for (int j = 0; j < model::RobotModel::kNj; ++j) {  // the leg of each joint, by name (hip, knee, ankle of left/right)
      const std::string& n = robot_.jointNames()[static_cast<std::size_t>(j)];
      const bool leg_joint = n.find("hip") != std::string::npos || n.find("knee") != std::string::npos || n.find("ankle") != std::string::npos;
      leg_of_joint_[static_cast<std::size_t>(j)] = !leg_joint ? -1 : (n.rfind("left_", 0) == 0 ? 0 : (n.rfind("right_", 0) == 0 ? 1 : -1));
    }
  }
  for (int j = 0; j < model::RobotModel::kNj; ++j) {
    const std::string& n = robot_.jointNames()[static_cast<std::size_t>(j)];
    if (n.find("shoulder") != std::string::npos || n.find("elbow") != std::string::npos || n.find("wrist") != std::string::npos)
      arm_joints_.push_back(j);
  }
  auto arms = std::make_unique<wbc::PostureTask>("arms", arm_joints_, c.getDouble("task.arms.kp"), c.getDouble("task.arms.kd"));
  setup(*arms, "arms");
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
  // Torque continuity (D-054): tau = the last certified torque at the lowest priority (decides only what every task above
  // leaves free). Weight 0: off (inactive).
  // Registered only with a positive weight: an inactive task still contributes zero rows to its level, which changes the
  // level's arithmetic (summation order) and therefore the bits of every solution.
  if (c.getDouble("task.torque_rate.weight", 0.0) > 0.0) {
    auto tr = std::make_unique<wbc::TorqueTask>("torque_rate", model::RobotModel::kNj);
    tr->level = c.getInt("task.torque_rate.level", 99);
    tr->weight.setConstant(c.getDouble("task.torque_rate.weight", 0.0));
    torque_rate_ = &dynamic_cast<wbc::TorqueTask&>(wbc_->addTask(std::move(tr)));
  }

  // ---- MPC ---------------------------------------------------------------------------------------------
  mpc::MpcSettings ms = mpcSettings(c);
  if (c.has("mpc.sigma_arm_joint")) {  // the arms are held near nominal by the WBC: plan them so (D-032)
    ms.ocp.sigma_joint_each = Eigen::VectorXd::Constant(model::RobotModel::kNj, ms.ocp.sigma_joint);
    for (int j : arm_joints_) ms.ocp.sigma_joint_each(j) = c.getDouble("mpc.sigma_arm_joint");
  }
  mpc_ = std::make_unique<mpc::CentroidalMpc>(robot_, q_nominal, ms);
  active_ = mpc_->makePolicy();
  for (auto& p : pending_) p = mpc_->makePolicy();
  sampler_.allocate(st_.sample);
  acceleration_feedforward_ = sampler_.accelerations = c.getBool("mpc.acceleration_feedforward", false);  // D-069
  const std::string wr = c.getString("mpc.wrench_reference", "plan");
  if (wr != "plan" && wr != "plan_and_feedback") throw std::invalid_argument("mpc.wrench_reference must be plan or plan_and_feedback");
  feedback_wrench_ = wr == "plan_and_feedback";
  pelvis_frame_ = robot_.model().getFrameId("pelvis");
  sampler_.interpolate_inputs = c.getBool("mpc.interpolate_inputs", sampler_.interpolate_inputs);  // D-062
  mpc_start_ = c.getDouble("mpc.start_time");
  mpc_period_ = c.getDouble("mpc.dt");
  policy_delay_ = c.getDouble("mpc.policy_delay");
  allow_unpinned_pool_ = c.getBool("mpc.allow_unpinned_pool", false);
  // A late certified policy is activated on receipt while it still covers the current time: it is fresher than the one it
  // replaces, and discarding it was measured to be worse under sustained overload (D-053 addendum: a 10 ms bound turned a
  // slow worker's safe stop into a fallback or a fall). Default: the policy's validity after its due time.
  max_lateness_ = c.getDouble("mpc.max_policy_lateness", c.getDouble("mpc.policy_validity") - policy_delay_);
  if (max_lateness_ < 0.0) throw std::invalid_argument("mpc.max_policy_lateness must be >= 0");
  unload_time_ = c.getDouble("gait.unload_time");
  if (policy_delay_ < 0.0 || policy_delay_ > (kPendingSlots - 2) * mpc_period_ + 1e-12)
    throw std::invalid_argument("mpc.policy_delay must be in [0, 2 mpc.dt] (pending-policy ring)");
  if (mpc_start_ < settle_time) throw std::invalid_argument("mpc.start_time must be after the anchor settling (0.5 s)");
  mismatch_bound_contact = c.getDouble("gait.max_late") + policy_delay_;
  contact_adaptation = c.getBool("mpc.contact_adaptation", true);
  late_touchdown_height = c.getDouble("mpc.late_touchdown_height", late_touchdown_height);
  standing_reanchor_tau = c.getDouble("mpc.standing_reanchor_tau", standing_reanchor_tau);
  standing_reanchor_max_rate = c.getDouble("mpc.standing_reanchor_max_rate", standing_reanchor_max_rate);
  recovery.enabled = c.getBool("recovery.enabled", recovery.enabled);
  recovery.margin = c.getDouble("recovery.margin", recovery.margin);
  recovery.max_step = c.getDouble("recovery.max_step", recovery.max_step);
  recovery.min_width = c.getDouble("recovery.min_width", recovery.min_width);
  recovery.t_swing = c.getDouble("recovery.t_swing", recovery.t_swing);
  recovery.lift_delay = c.getDouble("recovery.lift_delay", recovery.lift_delay);
  mismatch_bound_swing = policy_delay_ + 2.0 * mpc_period_;
}

MpcWbcController::~MpcWbcController() {
  stop_.store(true, std::memory_order_release);
  if (worker_.joinable()) worker_.join();
}

void MpcWbcController::setScheduler(MpcScheduler sched) {
  if (worker_.joinable()) throw std::logic_error("MpcWbcController::setScheduler: already running");
  // D-053 addendum: in realtime, pool helpers spin during a request; unpinned they may share a core with the control thread
  // (measured, 5 seeds x 60 s: 81 control ticks over 1.5 ms with an unpinned 3-thread pool, against 8 unpinned serial RTI-2,
  // 24 unpinned serial RTI-1 and 0 with everything pinned).
  if (sched == MpcScheduler::Realtime && mpc_->settings().threads > 1 && mpc_->settings().thread_cpus.empty() && !allow_unpinned_pool_)
    throw std::invalid_argument("realtime with mpc.threads > 1 needs mpc.thread_cpus (one dedicated CPU per helper, not the "
                                "control or MPC worker CPU; D-053) or mpc.allow_unpinned_pool = true (experiments)");
  scheduler_ = sched;
  if (sched != MpcScheduler::Realtime) return;
  MpcInput in;
  in.q.setZero(robot_.model().nq);
  in.v.setZero(robot_.model().nv);
  in.planner = planner_;
  in_ = std::make_unique<common::TripleBuffer<MpcInput>>(in);
  MpcOutput out;
  out.policy = mpc_->makePolicy();
  out_ = std::make_unique<common::TripleBuffer<MpcOutput>>(out);
  stop_.store(false, std::memory_order_release);
  worker_ = std::thread([this] { workerLoop(); });
  if (worker_cpu_ >= 0) {  // our own thread's affinity (no privilege, no scheduler or system change)
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(worker_cpu_, &set);
    if (pthread_setaffinity_np(worker_.native_handle(), sizeof(set), &set) != 0)
      throw std::runtime_error("MpcWbcController: cannot pin the MPC worker to CPU " + std::to_string(worker_cpu_));
  }
}

// The MPC worker (realtime scheduler): owns mpc_ exclusively; takes the most recent input, solves, publishes.
void MpcWbcController::workerLoop() {
  while (!stop_.load(std::memory_order_acquire)) {
    if (!in_->update()) {
      std::this_thread::sleep_for(std::chrono::microseconds(100));  // the worker may wait; the RT thread never does
      continue;
    }
    const int fticks = fault_ticks_.exchange(0, std::memory_order_acq_rel);
    if (fticks > 0) mpc_->injectPlanFault(static_cast<mpc::PlanFault>(fault_kind_.load(std::memory_order_relaxed)), fticks);
    const double stall = stall_s_.exchange(0.0, std::memory_order_acq_rel);
    if (stall > 0.0) std::this_thread::sleep_for(std::chrono::duration<double>(stall));  // injected fault
    const std::int64_t start_ns = mpc::monotonicNs();
    const MpcInput& in = in_->front();
    MpcOutput& o = out_->back();
    o.skipped_inputs = in.seq > worker_last_seq_ + 1 ? in.seq - worker_last_seq_ - 1 : 0;
    worker_last_seq_ = in.seq;
    o.seq = in.seq;
    o.t0 = in.t;
    o.request_ns = in.request_ns;
    o.request_published_ns = in.request_published_ns;
    o.worker_start_ns = start_ns;
    o.info = in.initialize ? mpc_->initialize(in.t, in.q, in.v, in.planner, o.policy)
                           : mpc_->update(in.t, in.q, in.v, in.planner, o.policy, in.request_ns);
    o.published = o.info.published;
    o.solve_done_ns = mpc::monotonicNs();
    o.output_published_ns = o.solve_done_ns;  // the hand-over itself is an index exchange (no copy)
    out_->publish();
  }
}

void MpcWbcController::injectPlanFault(mpc::PlanFault f, int ticks) {
  if (scheduler_ == MpcScheduler::Realtime) {
    fault_kind_.store(static_cast<int>(f), std::memory_order_relaxed);
    fault_ticks_.store(ticks, std::memory_order_release);
  } else {
    mpc_->injectPlanFault(f, ticks);
  }
}

// RT thread: take the worker's latest output; a published policy becomes active at t0 + policy_delay (or now,
// if it arrived later: a deadline miss).
void MpcWbcController::collectWorkerOutput(double t) {
  if (!out_->update()) return;
  const MpcOutput& o = out_->front();
  if (o.seq <= last_taken_seq_) return;
  // Gaps in the output sequence: inputs the worker skipped (it solves the latest), or outputs overwritten.
  st_.inputs_dropped += static_cast<long>(o.skipped_inputs);
  const std::uint64_t gap = o.seq - last_taken_seq_ - 1;
  st_.outputs_lost += static_cast<long>(gap > o.skipped_inputs ? gap - o.skipped_inputs : 0);
  last_taken_seq_ = o.seq;
  st_.last_request = {o.seq, o.request_ns, o.request_published_ns, o.worker_start_ns, o.solve_done_ns, o.output_published_ns,
                      mpc::monotonicNs()};
  st_.max_shift = std::max(st_.max_shift, o.info.shifted);
  st_.mpc_info = o.info;
  st_.mpc_ticked = true;
  ++st_.mpc_ticks;
  st_.last_arrival_age = t - o.t0;
  const mpc::PolicyArrival arrival = mpc::classifyArrival(o.published, o.t0, t, policy_delay_, max_lateness_);
  st_.last_arrival = arrival;
  switch (arrival) {
    case mpc::PolicyArrival::OnTime: ++st_.policies_on_time; break;
    case mpc::PolicyArrival::Late: ++st_.policies_late; ++st_.deadline_misses; break;
    case mpc::PolicyArrival::Expired: ++st_.policies_expired; ++st_.deadline_misses; break;
    case mpc::PolicyArrival::Rejected: ++st_.policies_rejected; break;
  }
  if (!o.published) return;
  ++st_.mpc_published;
  if (arrival == mpc::PolicyArrival::Expired) return;  // certified but too late: never activated (D-053)
  const int slot = freePendingSlot();
  pending_[static_cast<std::size_t>(slot)] = o.policy;  // same dimensions: no allocation
  pending_used_[static_cast<std::size_t>(slot)] = true;
  pending_seq_[static_cast<std::size_t>(slot)] = o.seq;
  pending_request_ns_[static_cast<std::size_t>(slot)] = o.request_ns;
  pending_at_[static_cast<std::size_t>(slot)] = std::max(o.t0 + policy_delay_, t);  // late: on receipt
}

// Lockstep: the request is solved inline; its stamps are the solve's (D-053).
void MpcWbcController::lockstepTiming(std::int64_t request_ns, int slot) {
  const std::int64_t done = mpc::monotonicNs();
  ++input_seq_;
  st_.last_request = {input_seq_, request_ns, request_ns, request_ns, done, done, done};
  // Lockstep: the solve takes no simulated time, so a certified policy is always on time (activated at t0 + delay).
  if (st_.mpc_info.published) ++st_.policies_on_time;
  else ++st_.policies_rejected;
  st_.last_arrival = st_.mpc_info.published ? mpc::PolicyArrival::OnTime : mpc::PolicyArrival::Rejected;
  pending_seq_[static_cast<std::size_t>(slot)] = input_seq_;
  pending_request_ns_[static_cast<std::size_t>(slot)] = request_ns;
}

int MpcWbcController::freePendingSlot() {
  int oldest = 0;
  for (int k = 0; k < kPendingSlots; ++k) {
    if (!pending_used_[static_cast<std::size_t>(k)]) return k;
    if (pending_at_[static_cast<std::size_t>(k)] < pending_at_[static_cast<std::size_t>(oldest)]) oldest = k;
  }
  return oldest;  // ring full (cannot happen with policy_delay <= 2 dt): the oldest pending policy is dropped
}

void MpcWbcController::publishPending(int slot, double t) {
  pending_used_[static_cast<std::size_t>(slot)] = true;
  pending_at_[static_cast<std::size_t>(slot)] = t + policy_delay_;
}

void MpcWbcController::activateDuePolicies(double t) {
  int best = -1;
  for (int k = 0; k < kPendingSlots; ++k) {
    const auto kk = static_cast<std::size_t>(k);
    if (!pending_used_[kk] || pending_at_[kk] > t + 1e-9) continue;
    if (best < 0 || pending_at_[kk] > pending_at_[static_cast<std::size_t>(best)]) best = k;
  }
  if (best < 0) return;
  std::swap(active_, pending_[static_cast<std::size_t>(best)]);  // vectors swap buffers: no allocation
  st_.policy_activated = true;
  st_.activated_seq = pending_seq_[static_cast<std::size_t>(best)];
  st_.activated_request_ns = pending_request_ns_[static_cast<std::size_t>(best)];
  st_.activated_ns = mpc::monotonicNs();
  for (int k = 0; k < kPendingSlots; ++k)  // the activated one and any older due ones are consumed
    if (pending_used_[static_cast<std::size_t>(k)] && pending_at_[static_cast<std::size_t>(k)] <= t + 1e-9)
      pending_used_[static_cast<std::size_t>(k)] = false;
}

void MpcWbcController::setGait(planning::GaitMode mode, double vx, double vy, double wz) {
  gait_mode_ = mode;
  gait_cmd_ << vx, vy, wz;
  planner_.setMode(mode);
  planner_.setVelocity(vx, vy, wz);
}

void MpcWbcController::initialize(const common::RobotState& state) {
  const auto& m = robot_.model();
  pinocchio::framesForwardKinematics(m, fk_, state.q);
  com0_ = pinocchio::centerOfMass(m, fk_, state.q);
  base_R0_ = fk_.oMf[m.getFrameId("pelvis")].rotation();
  q0_ = state.q.tail(model::RobotModel::kNj);
  arm_q0_.resize(static_cast<Eigen::Index>(arm_joints_.size()));
  for (std::size_t k = 0; k < arm_joints_.size(); ++k) arm_q0_(static_cast<Eigen::Index>(k)) = q0_(arm_joints_[k]);
  com_->c_ref = com0_;
  com_->dc_ref.setZero();
  com_->ddc_ref.setZero();
  base_->R_ref = base_R0_;
  posture_->q_ref = q0_;
  posture_->dq_ref.setZero(q0_.size());
  arms_->q_ref = arm_q0_;
  arms_->dq_ref.setZero(arm_q0_.size());
  last_tau_.setZero(model::RobotModel::kNj);
  // Real-time preparation (D-045): every contact pattern's WBC workspaces, solved once, so that contact changes,
  // failures and recoveries later do not allocate in the control loop.
  wbc_->prewarm(state.q, state.v);
  // The planner starts at standing on the initial feet; it is re-started on the settled anchors at the MPC start.
  planner_.reset(0.0, fk_.oMf[robot_.soleFrame(model::Side::Left)], fk_.oMf[robot_.soleFrame(model::Side::Right)], com0_);
}

void MpcWbcController::detectTouchdown(const common::RobotState& state, std::array<bool, 2>& touch,
                                       std::array<pinocchio::SE3, 2>& soles) {
  pinocchio::framesForwardKinematics(robot_.model(), fk_, state.q);
  for (int i = 0; i < 2; ++i) {
    soles[static_cast<std::size_t>(i)] = fk_.oMf[robot_.soleFrame(static_cast<model::Side>(i))];
    st_.sole[static_cast<std::size_t>(i)] = soles[static_cast<std::size_t>(i)].translation();
  }
  for (int i = 0; i < 2; ++i) {
    touch[static_cast<std::size_t>(i)] = false;
    if (wbc_->contactActive(i)) {
      touch_ticks_[static_cast<std::size_t>(i)] = 0;
      continue;
    }
    // Touchdown from kinematics only (D-030): the swing sole within 1.5 mm of the ground height (the other
    // foot's foothold, flat ground) for two consecutive ticks.
    const double ground = planner_.foothold(1 - i).translation().z();
    const double h = soles[static_cast<std::size_t>(i)].translation().z() - ground;
    touch_ticks_[static_cast<std::size_t>(i)] = h <= 0.0015 ? touch_ticks_[static_cast<std::size_t>(i)] + 1 : 0;
    touch[static_cast<std::size_t>(i)] = touch_ticks_[static_cast<std::size_t>(i)] >= 2;
    // Late touchdown (D-046): once the planner holds a late swing (the touchdown was due; the swing target keeps the
    // foot descending), a height <= late_touchdown_height (two ticks) is a touchdown. The estimated sole height can
    // stay a few millimetres above the ground in real contact (encoder and IMU orientation biases plus noise): the
    // 1.5 mm criterion missed such touchdowns and the robot fell in the sensor-bias sweep. Threshold: D-046.
    const auto ii = static_cast<std::size_t>(i);
    late_ticks_[ii] = planner_.holding(i) && h <= late_touchdown_height ? late_ticks_[ii] + 1 : 0;
    if (late_ticks_[ii] >= 2) touch[ii] = true;
    // Fault injection (D-043).
    // Delayed detection: the first detected touchdown of the foot arms the delay; detections are suppressed until
    // it has elapsed (the foot meanwhile stands on the ground while the WBC keeps it swinging).
    auto& delay = td_delay_s_[static_cast<std::size_t>(i)];
    auto& until = td_delay_until_[static_cast<std::size_t>(i)];
    // (Only a touchdown the planner would accept counts: right after lift-off the sole is still near the ground.)
    const bool acceptable = !planner_.stance(i) && planner_.sample(now_).foot[static_cast<std::size_t>(i)].phase >= planner_.settings().touchdown_window;
    if (delay > 0.0 && touch[static_cast<std::size_t>(i)] && (until > 0.0 || acceptable)) {
      if (until <= 0.0) until = now_ + delay;
      if (now_ < until) {
        touch[static_cast<std::size_t>(i)] = false;
      } else {
        delay = 0.0;
        until = 0.0;
      }
    }
    if (early_td_[static_cast<std::size_t>(i)] && !planner_.stance(i)) {
      const planning::PlanSample ps = planner_.sample(now_);
      if (ps.foot[static_cast<std::size_t>(i)].phase >= planner_.settings().touchdown_window) {
        touch[static_cast<std::size_t>(i)] = true;
        early_td_[static_cast<std::size_t>(i)] = false;
      }
    }
  }
}

void MpcWbcController::applyGaitEvents(const planning::GaitEvents& ev) {
  for (int i = 0; i < 2; ++i) {
    if (ev.liftoff[i]) wbc_->setContactActive(i, false);
    if (ev.touchdown[i]) {
      wbc_->setContactActive(i, true, planner_.foothold(i));  // the measured foothold (flat, ground height)
      ++st_.steps;
    }
    const bool c = wbc_->contactActive(i);
    st_.contact[static_cast<std::size_t>(i)] = c;
    swing_pos_[static_cast<std::size_t>(i)]->active = !c;
    swing_ori_[static_cast<std::size_t>(i)]->active = !c;
  }
  if (ev.late_touchdown_timeout && !st_.late_touchdown_timeout) {
    // A foot did not find the ground within max_late: no further steps (the planner keeps lowering this
    // foot until it touches down, then stands); reported in the status (D-035).
    st_.late_touchdown_timeout = true;
    gait_mode_ = planning::GaitMode::Stand;
    planner_.setMode(planning::GaitMode::Stand);
  }
}

void MpcWbcController::setSwingReferences(double t) {
  const planning::PlanSample ps = planner_.sample(t);
  for (int i = 0; i < 2; ++i) {
    const auto ii = static_cast<std::size_t>(i);
    if (wbc_->contactActive(i)) continue;
    const planning::FootPlan& f = ps.foot[ii];
    swing_pos_[ii]->p_ref = f.pose.translation();
    swing_pos_[ii]->v_ref = f.stance ? Eigen::Vector3d::Zero() : f.vel;  // planned stance, not yet touched down: hold
    swing_pos_[ii]->a_ref = f.stance ? Eigen::Vector3d::Zero() : f.acc;
    if (f.stance) swing_pos_[ii]->p_ref.z() -= planner_.settings().touchdown_depth;  // keep descending
    swing_ori_[ii]->R_ref = f.pose.rotation();
    swing_ori_[ii]->w_ref = Eigen::Vector3d(0.0, 0.0, f.stance ? 0.0 : f.yaw_rate);  // heading feed-forward (world z)
    swing_ori_[ii]->dw_ref = Eigen::Vector3d(0.0, 0.0, f.stance ? 0.0 : f.yaw_acc);
    st_.swing_ref[ii] = swing_pos_[ii]->p_ref;
  }
  // Unload a stance foot before its planned lift-off; otherwise track the MPC wrench.
  for (int i = 0; i < 2; ++i) {
    const auto ii = static_cast<std::size_t>(i);
    const bool c = wbc_->contactActive(i);
    const bool unloading = c && ps.time_to_liftoff[ii] < unload_time_;
    unload_fraction_[ii] = unloading ? std::max(0.0, ps.time_to_liftoff[ii]) / unload_time_ : 1.0;
    unload_[ii]->active = unloading;
    unload_[ii]->lambda_ref.setZero();
    wrench_[ii]->active = c && !unloading && st_.policy_ok && !shadow && use_policy_feedforward;
    // D-043 type B mismatch (the policy has this contact foot in swing): its policy wrench (zero) is not tracked.
    // Zero weight, not deactivation: the WBC's level dimensions stay the same (no re-sizing, no allocation).
    const bool track = !contact_adaptation || !st_.policy_ok || st_.sample.stance[ii];
    if (track) wrench_[ii]->weight = wrench_weight_[ii];
    else wrench_[ii]->weight.setZero();
  }
}

namespace {
// Convex hull of up to 8 points (Andrew's monotone chain; fixed capacity, no allocation), counter-clockwise.
int convexHull(std::array<Eigen::Vector2d, 8> p, int n, std::array<Eigen::Vector2d, 9>& h) {
  std::sort(p.begin(), p.begin() + n, [](const Eigen::Vector2d& a, const Eigen::Vector2d& b) { return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y()); });
  auto cross = [](const Eigen::Vector2d& o, const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
    return (a.x() - o.x()) * (b.y() - o.y()) - (a.y() - o.y()) * (b.x() - o.x());
  };
  int k = 0;
  for (int i = 0; i < n; ++i) {
    while (k >= 2 && cross(h[static_cast<std::size_t>(k - 2)], h[static_cast<std::size_t>(k - 1)], p[static_cast<std::size_t>(i)]) <= 0) --k;
    h[static_cast<std::size_t>(k++)] = p[static_cast<std::size_t>(i)];
  }
  for (int i = n - 2, lo = k + 1; i >= 0; --i) {
    while (k >= lo && cross(h[static_cast<std::size_t>(k - 2)], h[static_cast<std::size_t>(k - 1)], p[static_cast<std::size_t>(i)]) <= 0) --k;
    h[static_cast<std::size_t>(k++)] = p[static_cast<std::size_t>(i)];
  }
  return k - 1;  // the last point repeats the first
}
// Signed distance of x to a counter-clockwise convex polygon (> 0: outside) and the closest polygon point.
double signedDistance(const std::array<Eigen::Vector2d, 9>& h, int m, const Eigen::Vector2d& x, Eigen::Vector2d& closest) {
  bool inside = true;
  double best = 1e18;
  for (int i = 0; i < m; ++i) {
    const Eigen::Vector2d& a = h[static_cast<std::size_t>(i)];
    const Eigen::Vector2d& b = h[static_cast<std::size_t>((i + 1) % m)];
    const Eigen::Vector2d e = b - a;
    if (e.x() * (x.y() - a.y()) - e.y() * (x.x() - a.x()) < 0.0) inside = false;  // right of a CCW edge
    const double s = std::clamp((x - a).dot(e) / std::max(e.squaredNorm(), 1e-12), 0.0, 1.0);
    const Eigen::Vector2d q = a + s * e;
    const double d = (x - q).norm();
    if (d < best) {
      best = d;
      closest = q;
    }
  }
  if (inside) closest = x;
  return inside ? -best : best;
}
}  // namespace

// Recovery stepping (D-044). While standing (the planner stands, both feet in contact, no step in progress), the
// divergent component of motion xi = c + c_dot / omega (LIP, omega = sqrt(g / z_c)) is compared with the support
// polygon (convex hull of both soles' CoP rectangles, the WBC's). With the CoP saturated at the polygon point p
// closest to xi, xi(T) = p + (xi - p) exp(omega T): once xi is beyond the polygon no CoP inside it can stop the
// divergence, so a step is needed. Trigger: xi beyond the polygon by more than `margin`. Step: the foot on the side
// of xi (lateral), else the left; foothold at the predicted xi at touchdown, T = lift_delay + t_swing, then kept at
// least min_width laterally from the other foot (no crossing) and within max_step of where the foot is.
void MpcWbcController::recoveryStep(double t, const common::RobotState& state) {
  (void)t;
  st_.xi_outside = -1e9;
  if (!recovery.enabled || !mpc_started_ || planner_.mode() != planning::GaitMode::Stand || !planner_.stance(0) || !planner_.stance(1) ||
      planner_.recoveryStepActive() || !wbc_->contactActive(0) || !wbc_->contactActive(1))
    return;
  const auto& m = robot_.model();
  pinocchio::centerOfMass(m, fk_, state.q, state.v);
  const Eigen::Vector3d c = fk_.com[0], cv = fk_.vcom[0];
  const pinocchio::SE3& fl = planner_.foothold(0);
  const pinocchio::SE3& fr = planner_.foothold(1);
  const double zc = c.z() - 0.5 * (fl.translation().z() + fr.translation().z());
  if (!(zc > 0.2)) return;
  const double omega = std::sqrt(9.81 / zc);
  const Eigen::Vector2d xi = c.head<2>() + cv.head<2>() / omega;
  std::array<Eigen::Vector2d, 8> pts;
  int n = 0;
  for (int i = 0; i < 2; ++i) {
    const pinocchio::SE3& f = planner_.foothold(i);
    const double hx = wbc_->contact(i).half_x, hy = wbc_->contact(i).half_y;
    for (double sx : {-1.0, 1.0})
      for (double sy : {-1.0, 1.0}) pts[static_cast<std::size_t>(n++)] = (f.translation() + f.rotation() * Eigen::Vector3d(sx * hx, sy * hy, 0.0)).head<2>();
  }
  std::array<Eigen::Vector2d, 9> hull;
  const int hn = convexHull(pts, n, hull);
  Eigen::Vector2d p;
  const double out = signedDistance(hull, hn, xi, p);
  st_.xi_outside = out;
  st_.max_xi_outside = std::max(st_.max_xi_outside, out);
  if (out <= recovery.margin) return;
  // Heading frame: mean foot yaw.
  const double yl = std::atan2(fl.rotation()(1, 0), fl.rotation()(0, 0)), yr = std::atan2(fr.rotation()(1, 0), fr.rotation()(0, 0));
  const double yaw = yl + 0.5 * std::atan2(std::sin(yr - yl), std::cos(yr - yl));
  const Eigen::Matrix2d R = Eigen::Rotation2Dd(yaw).toRotationMatrix();
  const Eigen::Vector2d mid = 0.5 * (fl.translation().head<2>() + fr.translation().head<2>());
  const Eigen::Vector2d dh = R.transpose() * (xi - mid);
  const int side = dh.y() >= 0.0 ? 0 : 1;  // the foot on the DCM's side (a forward/backward push: the side it leans to)
  const double T = recovery.lift_delay + recovery.t_swing;
  const pinocchio::SE3& fs = planner_.foothold(1 - side);
  const pinocchio::SE3& fi = planner_.foothold(side);
  // While the stepping foot unloads and swings, the only ZMP is the stance foot: with the CoP at its point closest
  // to xi (the best it can do), xi(T) = p_s + (xi - p_s) exp(omega T). (Lifting a foot from centred standing is itself
  // a divergence toward the swing side of half the stance width.) The new foot is placed at xi(T): capture on it.
  std::array<Eigen::Vector2d, 8> sp;
  int sn = 0;
  {
    const double hx = wbc_->contact(1 - side).half_x, hy = wbc_->contact(1 - side).half_y;
    for (double sx : {-1.0, 1.0})
      for (double sy : {-1.0, 1.0}) sp[static_cast<std::size_t>(sn++)] = (fs.translation() + fs.rotation() * Eigen::Vector3d(sx * hx, sy * hy, 0.0)).head<2>();
  }
  std::array<Eigen::Vector2d, 9> shull;
  const int shn = convexHull(sp, sn, shull);
  Eigen::Vector2d ps;
  signedDistance(shull, shn, xi, ps);
  Eigen::Vector2d target = ps + (xi - ps) * std::exp(omega * T);
  Eigen::Vector2d rel = R.transpose() * (target - fs.translation().head<2>());
  if (side == 0) rel.y() = std::max(rel.y(), recovery.min_width);
  else rel.y() = std::min(rel.y(), -recovery.min_width);
  target = fs.translation().head<2>() + R * rel;
  Eigen::Vector2d delta = target - fi.translation().head<2>();
  if (delta.norm() > recovery.max_step) delta *= recovery.max_step / delta.norm();
  target = fi.translation().head<2>() + delta;
  const pinocchio::SE3 to(fi.rotation(), Eigen::Vector3d(target.x(), target.y(), fi.translation().z()));
  if (planner_.requestRecoveryStep(side, to, recovery.lift_delay, recovery.t_swing)) ++st_.recovery_steps;
}

// Lost stance contacts (D-043), from kinematics only (no force sensing): in double support both soles stand on the
// same flat ground (D-034), so a contact sole more than contact_loss_height above the other one (two ticks) has
// lifted. Relative heights need only the joint encoders and the base orientation, not the base position estimate.
// The contact is deactivated (no force is commanded through it); the planner still has the foot in stance, so the
// swing task pulls it back to its foothold, and its kinematic touchdown re-activates it there. In single support a
// lifted stance foot is not observable this way (the supervisor's tilt check is the backstop; stated limit).
void MpcWbcController::contactLossAndRecontact(double t, const std::array<bool, 2>& touch, const std::array<pinocchio::SE3, 2>& soles) {
  (void)t;
  for (int i = 0; i < 2; ++i) {
    const auto ii = static_cast<std::size_t>(i);
    if (contact_lost_[ii]) {
      if (touch[ii]) {  // back on the ground (detectTouchdown's criterion)
        wbc_->setContactActive(i, true, planner_.foothold(i));
        contact_lost_[ii] = false;
        ++st_.recontacts;
      }
    } else if (contact_adaptation && wbc_->contactActive(i) && wbc_->contactActive(1 - i)) {
      const double dz = soles[ii].translation().z() - soles[1 - ii].translation().z();
      lift_ticks_[ii] = dz > contact_loss_height ? lift_ticks_[ii] + 1 : 0;
      if (lift_ticks_[ii] >= 2) {
        wbc_->setContactActive(i, false);
        contact_lost_[ii] = true;
        lift_ticks_[ii] = 0;
        ++st_.contact_losses;
      }
    } else {
      lift_ticks_[ii] = 0;
    }
    const bool c = wbc_->contactActive(i);
    st_.contact[ii] = c;
    swing_pos_[ii]->active = !c;
    swing_ori_[ii]->active = !c;
  }
  // While a lost contact is re-established, plans that assume it are rejected and the policy goes stale: that is
  // part of this bounded recovery (reported as recovering, bounded by the supervisor's max_recovery), not a
  // missing-policy fault.
  st_.contact_recovering = contact_lost_[0] || contact_lost_[1];
}

// Contact-mode mismatch of the sampled policy against the WBC contact set (D-043). Returns false if a mismatch
// exceeded its bound (the policy is refused); otherwise adapts the references of this tick.
bool MpcWbcController::policyMismatch(double t) {
  bool expects_missing_contact = false, refuse = false;
  for (int i = 0; i < 2; ++i) {
    const auto ii = static_cast<std::size_t>(i);
    const bool planned = st_.sample.stance[ii], actual = wbc_->contactActive(i);
    if (planned == actual) {
      if (mismatch_since_[ii] >= 0.0) st_.max_mismatch_time = std::max(st_.max_mismatch_time, t - mismatch_since_[ii]);
      mismatch_since_[ii] = -1.0;
      continue;
    }
    if (mismatch_since_[ii] < 0.0) mismatch_since_[ii] = t;
    const double age = t - mismatch_since_[ii];
    st_.max_mismatch_time = std::max(st_.max_mismatch_time, age);
    if (planned) expects_missing_contact = true;
    if (age > (planned ? mismatch_bound_contact : mismatch_bound_swing) + 1e-9) refuse = true;
  }
  if (refuse) {
    ++st_.mismatch_refusals;
    return false;
  }
  if (mismatch_since_[0] >= 0.0 || mismatch_since_[1] >= 0.0) {
    ++st_.mismatch_ticks;
    ++st_.mismatch_ticks_adapted;
    // Type A: the feed-forward assumes support that is not there (dropped after the references are set).
    // Type B (a contact foot the policy has in swing): setSwingReferences tracks no policy wrench for it.
    adapt_feedforward_ = expects_missing_contact;
  }
  return true;
}

// Recovery references (D-041): the planner's own plan (LIP CoM with its velocity and acceleration, heading),
// nominal joint posture, no momentum or wrench feed-forward. The planner was asked to stand, so it finishes the
// current step and then holds a standing CoM between the feet.
void MpcWbcController::recoveryReferences(double t) {
  const planning::PlanSample ps = planner_.sample(t);
  com_->c_ref = ps.com;
  com_->dc_ref = ps.com_vel;
  com_->ddc_ref = ps.com_acc;
  // Heading: the planner's absolute yaw (as the MPC's reference); tilt: the initial pelvis's (its yaw removed).
  const double yaw0 = std::atan2(base_R0_(1, 0), base_R0_(0, 0));
  base_->R_ref = Eigen::AngleAxisd(ps.yaw - yaw0, Eigen::Vector3d::UnitZ()).toRotationMatrix() * base_R0_;
  base_->w_ref = Eigen::Vector3d(0.0, 0.0, ps.yaw_rate);
  base_->dw_ref.setZero();
  am_->h_ref.setZero();
  am_->hdot_ref.setZero();
  posture_->q_ref = q0_;
  posture_->dq_ref.setZero();
  posture_->ddq_ref.setZero();
}

// Capturability of a joint hold (D-052): a joint hold freezes the posture, so it can only stand if the DCM is inside the
// support polygon of the feet on the ground. Computed every tick with both feet in the contact set (the WBC anchors and
// its CoP rectangles; the state's CoM and CoM velocity), for the supervisor's choice between Fallback and Damping.
void MpcWbcController::holdCapturability(const common::RobotState& state) {
  st_.hold_dcm_margin = 1e9;
  if (!wbc_->contactActive(0) || !wbc_->contactActive(1)) return;
  pinocchio::centerOfMass(robot_.model(), fk_, state.q, state.v);
  const Eigen::Vector3d c = fk_.com[0], cv = fk_.vcom[0];
  const double zc = c.z() - 0.5 * (wbc_->contactAnchor(0).translation().z() + wbc_->contactAnchor(1).translation().z());
  if (!(zc > 0.2)) return;
  const Eigen::Vector2d xi = c.head<2>() + cv.head<2>() / std::sqrt(9.81 / zc);
  std::array<Eigen::Vector2d, 8> pts;
  int n = 0;
  for (int i = 0; i < 2; ++i) {
    const pinocchio::SE3& f = wbc_->contactAnchor(i);
    const double hx = wbc_->contact(i).half_x, hy = wbc_->contact(i).half_y;
    for (double sx : {-1.0, 1.0})
      for (double sy : {-1.0, 1.0}) pts[static_cast<std::size_t>(n++)] = (f.translation() + f.rotation() * Eigen::Vector3d(sx * hx, sy * hy, 0.0)).head<2>();
  }
  std::array<Eigen::Vector2d, 9> hull;
  const int hn = convexHull(pts, n, hull);
  Eigen::Vector2d p;
  st_.hold_dcm_margin = signedDistance(hull, hn, xi, p);
}

// Standing re-anchor (D-049). The estimate's horizontal position is unobservable and drifts (random walk; a biased
// estimator drifts at its velocity bias). Walking re-anchors the stance feet at every touchdown; standing would keep the
// anchors and footholds captured once, so the controller would move the true CoM against the drift until it leaves the
// support. A drift of the estimate frame moves both estimated soles by the same translation; a foot creeping on the
// ground (or a slip) moves one relative to the other. While standing, both anchors therefore follow only the COMMON
// (mean) displacement of the estimated soles from their anchors, in x and y, through a first-order lag tau and
// rate-limited: under a drift v the references lag by v tau instead of accumulating, and the contact position hold
// keeps resisting differential creep. Height and the flat sole stay as for touchdown anchors (D-030).
void MpcWbcController::standingReanchor(double t) {
  if (!(standing_reanchor_tau > 0.0) || last_t_ < 0.0 || shadow) return;
  if (planner_.mode() != planning::GaitMode::Stand || planner_.recoveryStepActive() || st_.contact_recovering) return;
  if (!wbc_->contactActive(0) || !wbc_->contactActive(1)) return;
  const double dt = t - last_t_;
  if (!(dt > 0.0)) return;
  const double alpha = std::min(1.0, dt / standing_reanchor_tau), max_step = standing_reanchor_max_rate * dt;
  Eigen::Vector2d d = Eigen::Vector2d::Zero();
  for (int i = 0; i < 2; ++i) d += 0.5 * (st_.sole[static_cast<std::size_t>(i)].head<2>() - wbc_->contactAnchor(i).translation().head<2>());
  d *= alpha;
  if (d.norm() > max_step) d *= max_step / d.norm();
  if (!planner_.reanchorStanding({d, d})) return;
  for (int i = 0; i < 2; ++i) {
    pinocchio::SE3 A = wbc_->contactAnchor(i);
    A.translation().head<2>() += d;
    wbc_->setContactActive(i, true, A);
  }
  st_.standing_reanchor_shift += d;
}

void MpcWbcController::setPolicyReferences(double t) {
  st_.policy_ok = sampler_.sample(active_, t, st_.sample);
  adapt_feedforward_ = false;
  if (st_.policy_ok && !shadow && contact_adaptation && !policyMismatch(t)) st_.policy_ok = false;  // refused: stale (D-043)
  if (st_.policy_ok && !contact_adaptation)  // pre-review: count only
    for (int i = 0; i < 2; ++i)
      if (st_.sample.stance[static_cast<std::size_t>(i)] != wbc_->contactActive(i)) {
        ++st_.mismatch_ticks;
        break;
      }
  st_.stale = !st_.policy_ok && active_.seq > 0;
  if (st_.policy_ok && st_.recovering) st_.recovering = false;  // a valid plan again (the gait stays stopped)
  if (st_.stale && stale_since_ < 0.0) stale_since_ = t;
  if (!st_.stale) stale_since_ = -1.0;
  if (st_.stale && !shadow) {
    ++st_.stale_ticks;
    // Grace: a plan published right after the expiry arrives at most policy_delay + one MPC period later; until
    // then the WBC follows the planner's references (consistent, not frozen) and the gait continues.
    const bool persistent = t - stale_since_ > policy_delay_ + mpc_period_ + 1e-9;
    if (persistent && !st_.recovering && planner_.mode() != planning::GaitMode::Stand) {
      // Start a recovery: no new step; the WBC follows the planner (bounded; reported to the supervisor).
      st_.recovering = true;
      recovery_start_ = t;
      ++st_.recoveries;
      gait_mode_ = planning::GaitMode::Stand;
      planner_.setMode(planning::GaitMode::Stand);
    }
    // A recovery is complete once the robot stands at rest: the planner stands with no lift-off scheduled, both
    // feet are in contact, the planned CoM is stationary and the CoM speed (last tick) is below 5 cm/s. Only then
    // is a still missing policy reported as stale (the supervisor's joint hold assumes a robot at rest).
    if (st_.recovering && planner_.mode() == planning::GaitMode::Stand && wbc_->contactActive(0) && wbc_->contactActive(1)) {
      const planning::PlanSample ps = planner_.sample(t);
      if (ps.time_to_liftoff[0] > 1e8 && ps.time_to_liftoff[1] > 1e8 && ps.com_vel.norm() < 1e-2 &&
          wbc_->state().data->vcom[0].norm() < 0.05)
        st_.recovering = false;
    }
    st_.recovery_time = st_.recovering ? t - recovery_start_ : 0.0;
    recoveryReferences(t);
    return;
  }
  if (!st_.policy_ok) {
    // Never extrapolate a policy. Hold the last position references and zero every rate and feed-forward
    // term (a frozen feed-forward of a stale stage would keep pushing, D-032). Before the first policy
    // arrives (one policy delay after the MPC start) the WBC holds the standing references: counted separately.
    if (active_.seq > 0) ++st_.stale_ticks;  // shadow mode (no recovery: the MPC is not applied)
    else ++st_.waiting_ticks;
    com_->dc_ref.setZero();
    com_->ddc_ref.setZero();
    base_->w_ref.setZero();
    base_->dw_ref.setZero();
    am_->h_ref.setZero();
    am_->hdot_ref.setZero();
    posture_->dq_ref.setZero();
    posture_->ddq_ref.setZero();
    return;
  }
  const mpc::PolicySample& s = st_.sample;
  st_.policy_age = t - active_.t0;
  if (shadow) {
    for (int i = 0; i < 2; ++i)
      if (s.stance[static_cast<std::size_t>(i)] != wbc_->contactActive(i)) {
        ++st_.mismatch_ticks;
        break;
      }
    return;
  }
  if (use_policy_references) {
    com_->c_ref = s.com;
    com_->dc_ref = s.com_vel;
    const Eigen::Quaterniond qb(s.q(6), s.q(3), s.q(4), s.q(5));  // Pinocchio stores (x, y, z, w)
    base_->R_ref = qb.toRotationMatrix();
    base_->w_ref = base_->R_ref * s.v.segment<3>(3);  // LOCAL -> world
    am_->h_ref.tail<3>() = robot_.mass() * s.hbar.tail<3>();
    posture_->q_ref = s.q.tail(model::RobotModel::kNj);
    posture_->dq_ref = s.v.tail(model::RobotModel::kNj);
  }
  base_->dw_ref.setZero();
  com_->ddc_ref = use_policy_feedforward ? s.com_acc : Eigen::Vector3d::Zero();
  am_->hdot_ref.tail<3>() = use_policy_feedforward ? s.ang_momentum_rate : Eigen::Vector3d::Zero();
  // The arm task keeps the nominal arm posture (set in initialize()): arms used as reaction masses struck
  // the torso (D-031/D-032); the MPC is told so through its arm posture tolerance.
  for (int i = 0; i < 2; ++i) wrench_[static_cast<std::size_t>(i)]->lambda_ref = s.wrench[static_cast<std::size_t>(i)];
  posture_->ddq_ref.setZero();
  if (acceleration_feedforward_ && !adapt_feedforward_) {
    base_->dw_ref = base_->R_ref * s.a.segment<3>(3);  // d/dt (R w_local) = R dw_local
    posture_->ddq_ref = s.a.tail(model::RobotModel::kNj);
  }
  if (adapt_feedforward_) {  // D-043 type A mismatch
    com_->ddc_ref.setZero();
    am_->hdot_ref.setZero();
  }
  if (diag_absolute_base_reference) {  // diagnostics (D-047): the recovery references' absolute pelvis orientation
    const planning::PlanSample ps = planner_.sample(t);
    const double yaw0 = std::atan2(base_R0_(1, 0), base_R0_(0, 0));
    base_->R_ref = Eigen::AngleAxisd(ps.yaw - yaw0, Eigen::Vector3d::UnitZ()).toRotationMatrix() * base_R0_;
    base_->w_ref = Eigen::Vector3d(0.0, 0.0, ps.yaw_rate);
  }
}

// D-069. The feedback of the WBC's CoM task, as a force, and of its pelvis orientation task, as a moment about the CoM if the
// body turned with the pelvis (locked rotational inertia), distributed over the stance feet by their planned load.
void MpcWbcController::addFeedbackToWrenchReferences(const common::RobotState& state) {
  const auto& m = robot_.model();
  pinocchio::computeCentroidalMap(m, fk_, state.q);  // joint placements, CoM, A_G (locked inertia in its base block)
  pinocchio::updateFramePlacements(m, fk_);
  const Eigen::Vector3d c = fk_.com[0];
  const Eigen::Vector3d dc = fk_.Ag.topRows<3>() * state.v / robot_.mass();
  const Eigen::Matrix3d R = fk_.oMf[pelvis_frame_].rotation();
  const Eigen::Vector3d force = robot_.mass() * (com_->kp * (com_->c_ref - c) + com_->kd * (com_->dc_ref - dc));
  const Eigen::Vector3d alpha = base_->kp * Eigen::Vector3d(pinocchio::log3(Eigen::Matrix3d(base_->R_ref * R.transpose()))) +
                                base_->kd * (base_->w_ref - R * state.v.segment<3>(3));
  const Eigen::Vector3d moment = fk_.Ag.block<3, 3>(3, 3) * (R.transpose() * alpha);  // A_G's base columns are LOCAL
  std::array<Eigen::Vector3d, 2> p;
  std::array<double, 2> share{};
  for (std::size_t i = 0; i < 2; ++i) {
    p[i] = fk_.oMf[robot_.soleFrame(static_cast<model::Side>(i))].translation();
    if (wbc_->contactActive(static_cast<int>(i)) && st_.sample.stance[i]) share[i] = std::max(0.0, st_.sample.wrench[i](2));
  }
  std::array<Wrench, 2> d;
  if (!distributeWrench(force, moment, c, p, share, 0.05, d)) return;
  for (std::size_t i = 0; i < 2; ++i) wrench_[i]->lambda_ref += d[i];
}

const wbc::WbcOutput& MpcWbcController::update(double t, const common::RobotState& state, common::MotorCommand& cmd) {
  st_.mpc_ticked = false;
  st_.policy_activated = false;
  // Guard (review finding 3): an invalid state never reaches Pinocchio, the planner, the MPC or the WBC. The
  // tick is a controller failure (bounded torque reuse; the safety supervisor decides beyond that).
  const bool state_ok = common::stateUsable(state, robot_.model().nq, robot_.model().nv);
  if (state_ok) tickReferences(t, state);
  if (torque_rate_ != nullptr && have_last_) torque_rate_->tau_ref = last_tau_;  // D-054: continuity w.r.t. the last certified torque
  else if (torque_rate_ != nullptr) torque_rate_->tau_ref.setZero();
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
    st_.reused = 0;
  } else {
    ++st_.wbc_failures;
    if (have_last_ && (st_.reused < max_reuse || !own_fallback)) {  // reuse of the last valid torque (bounded if own fallback)
      cmd.tau_ff = last_tau_;
      ++st_.reused;
    } else {  // joint PD hold of the initial posture
      cmd.tau_ff.setZero();
      cmd.q_des = q0_;
      cmd.dq_des.setZero();
      cmd.kp.setConstant(kp_hold_);
      cmd.kd.setConstant(kd_hold_);
      st_.fallback = true;
      ++st_.fallback_ticks;
    }
  }
  if (!st_.fallback && state_ok) {  // (pure torque: q_des is informational while kp = 0)
    cmd.q_des = state.q.tail(nj);
    cmd.dq_des.setZero();
  }
  st_.com_ref = com_->c_ref;
  if (state_ok) st_.com = wbc_->state().data->com[0];
  st_.orientation_error = base_->error.norm();
  st_.joint_recovery_rows = joint_recovery_->active_rows;
  st_.base_R_ref = base_->R_ref;
  st_.base_w_ref = base_->w_ref;
  st_.base_error = base_->error;
  st_.am_h_ref = am_->h_ref.tail<3>();
  st_.am_hdot_ref = am_->hdot_ref.tail<3>();
  return out;
}

// Everything before the WBC solve of one tick (settling, MPC start and schedule, gait events, references).
void MpcWbcController::tickReferences(double t, const common::RobotState& state) {
  now_ = t;
  // Settle: re-anchor the stance feet on their settled, loaded poses (D-030).
  if (!anchors_settled_ && t >= settle_time) {
    pinocchio::framesForwardKinematics(robot_.model(), fk_, state.q);
    for (int i = 0; i < 2; ++i) wbc_->setContactActive(i, true, fk_.oMf[robot_.soleFrame(static_cast<model::Side>(i))]);
    anchors_settled_ = true;
  }
  if (!mpc_started_ && t >= mpc_start_) {
    // Start: planner on the settled anchors and the current CoM; cold-start MPC solve (not real time).
    pinocchio::framesForwardKinematics(robot_.model(), fk_, state.q);
    const Eigen::Vector3d c = pinocchio::centerOfMass(robot_.model(), fk_, state.q);
    planner_.reset(t, wbc_->contactAnchor(0), wbc_->contactAnchor(1), c);
    planner_.setMode(shadow ? planning::GaitMode::Stand : gait_mode_);
    planner_.setVelocity(gait_cmd_(0), gait_cmd_(1), gait_cmd_(2));
    planner_.update(t, {false, false}, {wbc_->contactAnchor(0), wbc_->contactAnchor(1)});
    if (scheduler_ == MpcScheduler::Realtime) {  // cold start on the worker; the WBC stands meanwhile
      MpcInput& in = in_->back();
      in.request_ns = mpc::monotonicNs();
      in.seq = ++input_seq_;
      in.initialize = true;
      in.t = t;
      in.q = state.q;
      in.v = state.v;
      in.planner = planner_;
      in.request_published_ns = mpc::monotonicNs();
      in_->publish();
    } else {
      const int slot = freePendingSlot();
      const common::RobotState& ms = diag_mpc_state != nullptr ? *diag_mpc_state : state;
      const std::int64_t req = mpc::monotonicNs();
      st_.mpc_info = mpc_->initialize(t, ms.q, ms.v, planner_, pending_[static_cast<std::size_t>(slot)]);
      lockstepTiming(req, slot);
      st_.mpc_ticked = true;
      ++st_.mpc_ticks;
      if (st_.mpc_info.published) {
        ++st_.mpc_published;
        publishPending(slot, t);
      }
    }
    next_mpc_ = t + mpc_period_;
    mpc_started_ = true;
    activateDuePolicies(t);  // zero delay
  } else if (mpc_started_) {
    std::array<bool, 2> touch{};
    std::array<pinocchio::SE3, 2> soles;
    detectTouchdown(diag_contact_state != nullptr ? *diag_contact_state : state, touch, soles);
    if (planner_.settings().responsive_footholds) {  // D-063: the measured DCM, the state the WBC uses
      pinocchio::centerOfMass(robot_.model(), fk_, state.q, state.v);
      planner_.setMeasuredDcm(fk_.com[0].head<2>() + fk_.vcom[0].head<2>() / planner_.naturalFrequency());
      st_.foothold_shift = planner_.footholdShift().norm();
      st_.max_foothold_shift = std::max(st_.max_foothold_shift, st_.foothold_shift);
    }
    applyGaitEvents(planner_.update(t, touch, soles));
    contactLossAndRecontact(t, touch, soles);
    recoveryStep(t, state);
    standingReanchor(t);
    holdCapturability(state);
    if (scheduler_ == MpcScheduler::Realtime) collectWorkerOutput(t);
    if (t >= next_mpc_ - 1e-9) {
      if (scheduler_ == MpcScheduler::Realtime) {  // hand this tick's state and plan to the worker
        MpcInput& in = in_->back();
        in.request_ns = mpc::monotonicNs();
        in.seq = ++input_seq_;
        in.initialize = false;
        in.t = t;
        in.q = state.q;
        in.v = state.v;
        in.planner = planner_;
        in.request_published_ns = mpc::monotonicNs();
        in_->publish();
      } else {
        const int slot = freePendingSlot();
        const common::RobotState& ms = diag_mpc_state != nullptr ? *diag_mpc_state : state;
        const std::int64_t req = mpc::monotonicNs();
        st_.mpc_info = mpc_->update(t, ms.q, ms.v, planner_, pending_[static_cast<std::size_t>(slot)], req);
        lockstepTiming(req, slot);
        st_.max_shift = std::max(st_.max_shift, st_.mpc_info.shifted);
        st_.mpc_ticked = true;
        ++st_.mpc_ticks;
        if (st_.mpc_info.published) {
          ++st_.mpc_published;
          publishPending(slot, t);
        }
      }
      // The next request on the MPC grid (start + k period): after a late tick this skips the missed grid times
      // instead of issuing them back to back (the warm start is shifted by the elapsed time either way).
      next_mpc_ = mpc_start_ + mpc_period_ * (std::floor((t - mpc_start_) / mpc_period_ + 1e-9) + 1.0);
    }
    activateDuePolicies(t);  // policies whose availability time t0 + delay has come (zero delay: this tick's)
  }
  if (mpc_started_) {
    st_.phase = shadow ? "shadow" : "mpc";
    setPolicyReferences(t);
    setSwingReferences(t);
    if (feedback_wrench_ && st_.policy_ok && !shadow && !adapt_feedforward_) addFeedbackToWrenchReferences(state);
  }
  // Contact-aware joint-limit recovery (D-051): no recovery rows on the joints of a leg in the contact set.
  for (int j = 0; j < model::RobotModel::kNj; ++j) {
    const int leg = leg_of_joint_[static_cast<std::size_t>(j)];
    joint_recovery_->enabled(j) = (leg >= 0 && wbc_->contactActive(leg)) ? 0.0 : 1.0;
  }
  confidence_.update(last_t_ >= 0.0 ? t - last_t_ : 0.0, {wbc_->contactActive(0), wbc_->contactActive(1)}, unload_fraction_);
  last_t_ = t;
}

}  // namespace hc::controllers
