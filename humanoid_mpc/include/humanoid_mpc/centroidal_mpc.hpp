// Kinematic-centroidal MPC runner (D-021): O1 = SQP with equality projection over HPIPM, full-step RTI
// (one iteration per tick), the publication gate, receding-horizon warm start, and the rejection policy:
//   published tick: plan -> policy (t0 = t), then the guess is shifted by one stage;
//   rejected tick (solver status or gate): nothing is published (the previous policy stays in force until
//   its validity expires); the NEXT tick re-seeds the guess at its own fresh measurement with the
//   references (re-seeding at the rejected tick's state would linearize one period behind) and may take
//   iterations_after_reject iterations.
// Each tick configures every stage from the gait planner sampled at t + k dt: contact mode, footholds,
// swing targets, state reference (CoM -> base, heading, nominal joints) and the gravity-compensating
// input reference for the stage's contact mode. The warm start is shifted by the elapsed time in whole stages.
// Not real-time safe (allocates in diagnostics); it runs in the MPC thread (M8) or in lockstep (sim).
#pragma once

#include "humanoid_common/worker_pool.hpp"
#include "humanoid_interface/centroidal_ocp.hpp"
#include "humanoid_mpc/plan_gate.hpp"
#include "humanoid_mpc/policy.hpp"
#include "humanoid_optimization/ocp/sqp_solver.hpp"
#include "humanoid_planning/gait_planner.hpp"

#include <pinocchio/multibody/data.hpp>

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <vector>

namespace hc::mpc {

struct MpcSettings {
  CentroidalSettings ocp;            // N, dt (= the MPC period), mu, weights
  int iterations = 1;                // SQP iterations per tick (RTI)
  int iterations_after_reject = 1;   // SQP iterations on the tick after a rejection (fresh re-seed)
  bool line_search = false;          // full step (D-021)
  int cold_start_iterations = 50;    // initialize()
  int qp_iter_max = 100;
  bool qp_warm_start = false;        // central-path warm start of the QPs of warm requests (D-059)
  double qp_warm_mu_shifted = 1e-1, qp_warm_mu_next = 1e-3;
  double policy_validity = 0.1;      // [s] after t0 (<= N dt)
  double unload_time = 0.0;          // [s] normal-force ramp to zero before a planned lift-off (0: off)
  bool lip_input_reference = true;   // input reference from the plan's CoM acceleration and ZMP (D-033)
  // D-060: the LIP input reference states its wrenches at the planned footholds (false: at the soles of the reference
  // configuration, which are up to the CoM sway away from the feet; the pre-D-060 behaviour).
  bool foothold_input_reference = false;
  // Warm start shifted by the elapsed time between solves (D-041, review finding 5); false reproduces the
  // pre-review behaviour (one stage per published solve, whatever the elapsed time) for comparisons only.
  bool shift_by_elapsed_time = true;
  // Event-triggered adaptive RTI (D-052, end-to-end deadline D-053): RTI with `iterations` per tick stays the baseline; up
  // to adaptive_iterations more SQP iterations are taken in a request when (a) the gate rejects the plan on a criterion
  // that iterating reduces (dynamics defect, stance residual) or (b) the contact mode of stages 0..2 changed since the
  // warm start (an accepted early or late touchdown). An extra iteration starts only if the request's elapsed time since
  // its REQUEST stamp (built by the control thread; preparation, queueing and the first iteration included) plus a
  // conservative prediction of the iteration, of the gate and of the policy copy, plus adaptive_margin_us (scheduling
  // and hand-over), fits adaptive_deadline_us (the policy delay). A plan the gate certified before an extra iteration is
  // kept and published if the extra iteration does not end in a certified plan. The gate is unchanged. 0: off (RTI-1).
  int adaptive_iterations = 0;
  double adaptive_deadline_us = 20000.0;  // [us] from the request (= mpc.policy_delay)
  double adaptive_margin_us = 1000.0;     // [us] scheduling and hand-over margin (control-thread tick phase, wake-up)
  double adaptive_cost_factor = 1.25;     // the predicted iteration time is this factor times the estimate below
  GateSettings gate;
  // Stage-parallel evaluation (D-053): participants of the persistent worker pool, the MPC thread included (1: serial,
  // the reference). thread_cpus: one CPU per helper thread (threads - 1), or empty (unpinned). pool_spin_us: how long an
  // idle helper spins for the next region before it sleeps.
  int threads = 1;
  std::vector<int> thread_cpus;
  double pool_spin_us = 200.0;
  bool pool_hold = true;  // helpers spin for the whole request (no wake-up after the serial HPIPM solve); sleep between requests
};

// Monotonic wall clock [ns] for deadline accounting (steady_clock; never simulation time; D-053).
inline std::int64_t monotonicNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Wall-clock phase times of one MPC request [us] (D-053), summed over every SQP iteration and gate pass of the request.
// Fixed size: it crosses the realtime scheduler's triple buffer inside MpcTickInfo.
struct MpcPhaseTimes {
  double measured_state = 0.0;    // centroidal momentum of the measured state
  double shift = 0.0;             // warm-start shift (or re-seed)
  double plan_sampling = 0.0;     // GaitPlanner::sample over the horizon (configure)
  double reference_inputs = 0.0;  // CentroidalOcp::referenceInput over the horizon (configure)
  double ocp_config = 0.0;        // the rest of configure (stage data, state references, guess repair)
  // SQP (ocp::SqpTimings, summed over solve() calls)
  double eval_derivatives = 0.0, eval_values = 0.0, linearize = 0.0;
  double qp_project = 0.0, qp_recreate = 0.0, qp_pack = 0.0, qp_solve = 0.0, qp_unpack = 0.0, qp_recover = 0.0, qp_scale = 0.0;
  double qp_check = 0.0, line_search = 0.0, residuals = 0.0, sqp_logging = 0.0;
  double sqp_total = 0.0;         // solve() wall time (includes the above)
  double gate = 0.0;              // every gate pass of the request
  double policy_copy = 0.0;       // copying a published plan into the output policy
  double total = 0.0;             // entry of update()/initialize() to return
  int eval_derivative_passes = 0, eval_value_passes = 0, gate_passes = 0, sqp_calls = 0, qp_iterations = 0;
  int qp_cold_retries = 0;        // warm-started QPs solved again cold (D-059)
  // Per SQP iteration of the request (first kMaxIter): wall time, QP interior-point iterations, HPIPM solve time.
  static constexpr int kMaxIter = 4;
  std::array<float, kMaxIter> iter_us{}, iter_qp_solve_us{};
  std::array<int, kMaxIter> iter_qp_iterations{};
};

struct MpcTickInfo {
  bool published = false;
  const char* reason = "";           // rejection reason: "solver" or the gate's criterion
  ocp::SqpStatus status = ocp::SqpStatus::IterationLimit;
  int iterations = 0;
  bool reseeded = false;             // the guess was re-seeded at this tick's measurement (previous iterate unusable)
  int shifted = -1;                  // stages the warm start was shifted by (elapsed time / dt); -1: re-seeded
  int extra_iterations = 0;          // adaptive RTI (D-052): iterations taken beyond the tick's base count
  const char* extra_trigger = "";    // "gate" | "transition" | "" (none)
  bool budget_refused = false;       // an extra iteration was wanted but the deadline did not allow it
  bool candidate_restored = false;   // the extra iteration did not end certified: the plan certified before it was published
  double predicted_end_us = 0.0;     // adaptive: predicted request age at the end of the last extra iteration considered
  double request_age_us = 0.0;       // request age when update() returned (monotonic, from the request stamp)
  double solve_us = 0.0;             // SQP (evaluation, QP) [us]
  double total_us = 0.0;             // configuration + SQP + gate + publication [us]
  // NLP residuals at the returned iterate; NaN on warm RTI ticks, which skip the final linearization (D-053): the gate's
  // own evaluation certifies the plan.
  double stationarity = 0.0, primal = 0.0;
  PlanGate gate;
  // Tags of the request (D-053 latency analysis): stage-0 stance (bit 0 left, bit 1 right), a swing stage anywhere in the
  // horizon (walking), a contact mode of stages 0..2 changed against the warm start (transition).
  std::uint8_t stance0 = 3;
  bool horizon_swing = false, transition_near = false, cold = false;
  MpcPhaseTimes phases;
};

// Fault injection (tests and experiments, review finding 2): corrupt the solved plan before the gate.
enum class PlanFault {
  None,
  NonFinite,          // NaN in the last stage's input (outside the WBC's window: only the whole-horizon check sees it)
  InitialState,       // x_0's base position moved 1 cm away from the measured state
  ExtraIterationFailure,  // adaptive RTI: the next extra iteration's solver status is reported as failed (tests)
  Defect,             // x_3's base position moved 5 mm (a dynamics defect at stages 2 and 3)
  LateFriction,       // stage 5 left-foot tangential force at twice the friction cone (beyond the old 3-stage gate)
  SolverFailure,      // the solver's status reported as failed (the gate still runs)
};

// Where stage k of a plan starting at t samples the contact schedule: its midpoint, plus 1 us (D-071). Contact changes lie on the
// 2 ms grid of the control ticks, stage midpoints on a 20 ms grid offset by 10 ms: every tenth possible change falls exactly on
// a midpoint. Without the offset, round-off then decided its stage differently from one plan to the next (a touchdown at
// 5.770 s counted from stage 5 of the plan of 5.66 s and from stage 5 of the plan of 5.68 s alternately, i.e. 5.76 and 5.78),
// RTI-1 could not follow, seven plans in a row were rejected, and the gait stopped at the 4th step in 2 to 3 % of walks.
// The offset is far above round-off (1e-12 s after hours) and far below a control tick: a change exactly on a midpoint counts
// from that stage, every time, and nothing else moves. The terminal node samples at its own time.
constexpr double kStageSampleOffset = 1e-6;  // [s]
inline double stageSampleTime(double t, int k, int N, double dt) { return k < N ? t + (k + 0.5) * dt + kStageSampleOffset : t + k * dt; }

class CentroidalMpc {
 public:
  // q_nominal: the joint posture reference (its joints are used; base pose comes from the planner).
  CentroidalMpc(const model::RobotModel& robot, const Eigen::VectorXd& q_nominal, MpcSettings settings);
  ~CentroidalMpc();

  // MPC state x = (h_G / m, q) from a configuration and velocity (Pinocchio conventions, LOCAL base velocity).
  void measuredState(const Eigen::VectorXd& q, const Eigen::VectorXd& v, Eigen::VectorXd& x);
  // First solve (cold start from the references, cold_start_iterations; not real time).
  MpcTickInfo initialize(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v, const planning::GaitPlanner& plan, MpcPolicy& out);
  // One real-time iteration at time t from the measured (q, v). request_ns: the request's monotonic stamp (monotonicNs())
  // from which the adaptive deadline is counted; 0: the entry of update().
  MpcTickInfo update(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v, const planning::GaitPlanner& plan, MpcPolicy& out,
                     std::int64_t request_ns = 0);

  const CentroidalOcp& ocp() const { return *ocp_; }
  ocp::SqpSolver& solver() { return *solver_; }  // diagnostics (D-059: QP observer)
  const MpcSettings& settings() const { return s_; }
  MpcPolicy makePolicy() const;      // allocated for this MPC's dimensions
  // The next `ticks` solves get this fault before the gate (fault injection; see PlanFault).
  void injectPlanFault(PlanFault f, int ticks = 1) {
    fault_ = f;
    fault_ticks_ = ticks;
  }
  const Eigen::VectorXd& lastMeasuredState() const { return x_; }
  // The last solve's iterate (stage 0 = the time of that solve), published or not, until the next update() shifts it
  // (diagnostics).
  const std::vector<Eigen::VectorXd>& plannedStates() const { return xs_; }
  const std::vector<Eigen::VectorXd>& plannedInputs() const { return us_; }

 private:
  void configure(double t, const planning::GaitPlanner& plan);
  void stateReference(const planning::PlanSample& ps, Eigen::VectorXd& x_ref) const;
  MpcTickInfo solveAndPublish(double t, int iterations, bool cold, MpcPolicy& out);
  void addSqp(const ocp::SqpResult& r);  // accumulates a solve()'s timings into ph_
  MpcPhaseTimes ph_;                     // phase times of the current request (reset on entry)
  std::int64_t request_ns_ = 0;          // the current request's monotonic stamp (adaptive deadline)
  double iteration_cost_us_ = 0.0;       // decaying maximum of measured warm-iteration times (adaptive prediction)
  std::vector<Eigen::VectorXd> cand_xs_, cand_us_;  // the certified plan before an extra iteration (preallocated)
  std::chrono::steady_clock::time_point entry_;

  const model::RobotModel& robot_;
  MpcSettings s_;
  std::unique_ptr<CentroidalOcp> ocp_;
  std::unique_ptr<common::WorkerPool> pool_;  // null: serial (threads = 1)
  std::unique_ptr<ocp::SqpSolver> solver_;
  pinocchio::Data data_;
  Eigen::VectorXd q_nominal_, x_, x_ref_, u_ref_tmp_;
  Eigen::Vector3d com_minus_base_;   // standing CoM minus base position (base frame = heading frame)
  std::vector<Eigen::VectorXd> xs_, us_;
  std::vector<std::array<bool, 2>> guess_stance_;
  bool reseed_ = false;              // the previous iterate is unusable as a warm start
  double guess_t0_ = 0.0;            // time of the warm start's stage 0
  int last_shift_ = -1;
  bool transition_near_ = false;     // configure(): a contact mode of stages 0..2 differs from the warm start's
  void shiftGuess(int n);
  GateWorkspace gate_ws_;
  PlanFault fault_ = PlanFault::None;
  int fault_ticks_ = 0;
  void applyFault(ocp::SqpStatus& status);
};

}  // namespace hc::mpc
