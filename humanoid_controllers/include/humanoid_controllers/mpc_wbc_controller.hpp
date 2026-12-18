// Centroidal MPC + WBC (lockstep simulation form of the M8 architecture). Per 500 Hz tick:
//   1. kinematic touchdown detection (no foot force sensors) -> GaitPlanner::update -> WBC contact set
//      (the WBC contact set is the authority; lift-off deactivates, an accepted touchdown activates the
//      contact at the measured foothold);
//   2. every MPC period: CentroidalMpc::update from this tick's state; a published policy becomes
//      available policy_delay later (0 or one MPC period);
//   3. the active policy is sampled at t and sets the WBC task references (CoM position/velocity and
//      wrench feed-forward acceleration, angular momentum and its rate, pelvis orientation, joint
//      posture, contact wrenches); swing feet follow the planner's swing targets;
//   4. the WBC solves; failures reuse the last torque for max_reuse ticks, then a joint PD hold.
// Before mpc_start_time the WBC holds the initial posture alone (the stance anchors are re-captured on the
// settled feet at settle_time). A policy that does not cover t is never extrapolated: the previous
// references are kept and the tick is counted as stale.
// Shadow mode: the MPC runs and is sampled, but the WBC keeps the standing references (validation).
// The MPC solve runs inside update() (lockstep): this class is for simulation; M8 moves the MPC to its
// own thread with a triple buffer.
#pragma once

#include "humanoid_common/config.hpp"
#include "humanoid_controllers/contact_confidence.hpp"
#include "humanoid_common/triple_buffer.hpp"
#include "humanoid_common/types.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mpc/centroidal_mpc.hpp"
#include "humanoid_mpc/policy.hpp"
#include "humanoid_planning/gait_planner.hpp"
#include "humanoid_wbc/tasks.hpp"
#include "humanoid_wbc/whole_body_controller.hpp"

#include <pinocchio/multibody/data.hpp>

#include <array>
#include <atomic>
#include <memory>
#include <thread>
#include <vector>

namespace hc::controllers {

struct MpcWbcStatus {
  const char* phase = "settle";        // settle | mpc | shadow
  bool wbc_ok = false, fallback = false;
  int reused = 0;
  long wbc_failures = 0, fallback_ticks = 0;
  std::array<bool, 2> contact{{true, true}};  // WBC contact set
  // MPC (lockstep)
  bool mpc_ticked = false;             // an MPC solve happened in this update
  mpc::MpcTickInfo mpc_info;           // of the last solve
  long mpc_ticks = 0, mpc_published = 0;
  bool policy_ok = false;              // the active policy covered t this tick
  long stale_ticks = 0;                // ticks without a covering policy after the first one was active
  long waiting_ticks = 0;              // ticks between the MPC start and the first policy (policy delay)
  // Recovery from rejected or missing policies (D-041): when the active policy expires (no valid plan for
  // policy_validity), the controller stops stepping (the planner finishes the current step, then stands) and the
  // WBC tracks the planner's own dynamically consistent references instead of frozen policy references. It is
  // bounded: `recovering` is reported to the safety supervisor, which escalates if it lasts longer than
  // max_recovery; once the robot stands, a still missing policy is reported as stale (supervisor joint hold).
  // Contact-mode mismatch between the active policy (its stance at t) and the WBC contact set (D-043):
  //   A: the policy expects a contact the WBC does not have (late touchdown, a lost contact): the policy's CoM
  //      acceleration and angular-momentum-rate feed-forward (which assume that support) are dropped;
  //      bounded by the planner's late-touchdown limit plus one policy delay;
  //   B: the policy has a foot in swing that the WBC has in contact (early touchdown): that foot's policy wrench
  //      (zero) is not tracked; bounded by policy_delay + two MPC periods (new plans include the touchdown).
  // Beyond its bound the policy is refused (treated as stale: planner references, then the recovery).
  long mismatch_ticks_adapted = 0;     // ticks with a mismatch handled by adaptation
  long mismatch_refusals = 0;          // ticks the policy was refused for a mismatch beyond its bound
  double max_mismatch_time = 0.0;      // [s] longest mismatch episode
  long contact_losses = 0;             // stance contacts the kinematics showed lifted (deactivated, D-043)
  long recontacts = 0;                 // lost contacts re-established at their footholds
  bool contact_recovering = false;     // a lost contact is being re-established (reported as recovering: bounded)
  // Recovery stepping (D-044): while standing, a DCM beyond the support polygon triggers one step.
  double foothold_shift = 0.0, max_foothold_shift = 0.0;  // responsive footholds (D-063) [m]
  long recovery_steps = 0;
  int joint_recovery_rows = 0;         // joints the WBC's joint-limit recovery task weighted this tick (D-051)
  // Capturability of a joint hold (D-052): signed distance [m] of the DCM from the convex hull of both stance soles' CoP
  // rectangles (WBC anchors), negative inside; +1e9 when not both feet are in the contact set.
  double hold_dcm_margin = 1e9;
  Eigen::Vector2d standing_reanchor_shift = Eigen::Vector2d::Zero();  // [m] net standing re-anchor shift since start (D-049)
  double xi_outside = -1e9;            // [m] signed distance of the DCM beyond the support polygon (> 0: outside), this tick
  double max_xi_outside = -1e9;        // [m] largest over the run
  bool stale = false;                  // this tick ran without a covering policy (after the first one)
  bool recovering = false;             // a recovery is in progress (stale, stepping not yet finished)
  long recoveries = 0;                 // recoveries started
  double recovery_time = 0.0;          // [s] since the current recovery started
  long mismatch_ticks = 0;             // policy contact mode at t differs from the WBC contact set
  double policy_age = 0.0;             // t - t0 of the active policy [s]
  mpc::PolicySample sample;            // policy sample of this tick (valid if policy_ok)
  // Realtime scheduler (M8): MPC solves on a worker thread
  long deadline_misses = 0;            // certified policies received after t0 + policy_delay (late + expired)
  // Arrival classes (D-053, mpc::PolicyArrival): late = activated on receipt within mpc.max_policy_lateness (default: while
  // the policy still covers the current time); expired = certified but later than that, discarded (never activated).
  long policies_on_time = 0, policies_late = 0, policies_expired = 0, policies_rejected = 0;
  mpc::PolicyArrival last_arrival = mpc::PolicyArrival::OnTime;
  long inputs_dropped = 0;             // MPC inputs never solved: overwritten before the worker took them (worker busy;
                                       // counted by the worker from the input sequence numbers, D-041)
  long outputs_lost = 0;               // worker outputs overwritten before the RT thread collected them
  int max_shift = 0;                   // largest warm-start shift of a solve [stages] (elapsed time between solves)
  double last_arrival_age = 0.0;       // arrival time - t0 of the last policy [s]
  // End-to-end timing of the last collected MPC request on the monotonic wall clock (D-053; never simulation time).
  // Realtime: RT thread (request, received), worker (start, solve done, output published). Lockstep: the inline solve
  // (request = worker start, solve done = output published = received).
  struct RequestTiming {
    std::uint64_t seq = 0;
    std::int64_t request_ns = 0;            // RT thread: start of the request (state and planner copied)
    std::int64_t request_published_ns = 0;  // RT thread: request handed over
    std::int64_t worker_start_ns = 0;       // worker: request taken
    std::int64_t solve_done_ns = 0;         // worker: CentroidalMpc returned (plan copied into the output policy)
    std::int64_t output_published_ns = 0;   // worker: output handed over
    std::int64_t received_ns = 0;           // RT thread: output collected
    int cpu_start = -1, cpu_end = -1;       // worker: the CPU it ran on when it took the request and when it finished (D-071)
  };
  RequestTiming last_request;
  bool policy_activated = false;       // a pending policy became active this tick
  std::uint64_t activated_seq = 0;     // its request sequence number
  std::int64_t activated_request_ns = 0, activated_ns = 0;  // its request time and the activation time (monotonic)
  // Gait
  int steps = 0;
  bool late_touchdown_timeout = false;
  // Tracking
  Eigen::Vector3d com_ref = Eigen::Vector3d::Zero(), com = Eigen::Vector3d::Zero();
  double orientation_error = 0.0;
  // WBC pelvis-orientation and angular-momentum task references and feedback of this tick (diagnostics, D-047):
  // R_ref, w_ref (world), the error log3(R_ref R^T) (world axes), h_ref / hdot_ref angular parts [N m s, N m].
  Eigen::Matrix3d base_R_ref = Eigen::Matrix3d::Identity();
  Eigen::Vector3d base_w_ref = Eigen::Vector3d::Zero(), base_error = Eigen::Vector3d::Zero();
  Eigen::Vector3d am_h_ref = Eigen::Vector3d::Zero(), am_hdot_ref = Eigen::Vector3d::Zero();
  std::array<Eigen::Vector3d, 2> swing_ref{{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()}};
  std::array<Eigen::Vector3d, 2> sole{{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()}};
};

enum class MpcScheduler { Lockstep, Realtime };

class MpcWbcController {
 public:
  // cfg: a WBC configuration (wbc.*, task.*) merged with mpc.conf (mpc.*, gait.*, task.wrench.*).
  MpcWbcController(const model::RobotModel& robot, const common::Config& cfg, const Eigen::VectorXd& q_nominal);
  ~MpcWbcController();
  void initialize(const common::RobotState& state);
  const wbc::WbcOutput& update(double t, const common::RobotState& state, common::MotorCommand& cmd);
  // Gait command (applied by the planner at its next opportunity).
  void setGait(planning::GaitMode mode, double vx = 0.0, double vy = 0.0, double wz = 0.0);
  // Lockstep (default): the MPC is solved inside update() and its policy is available policy_delay after its
  // state (simulated latency). Realtime: a worker thread solves; update() only hands inputs and outputs
  // through triple buffers (never blocks, no allocation); a policy becomes active at t0 + policy_delay, or on
  // arrival if later (counted as a deadline miss). Call before initialize(); the worker stops in the destructor.
  void setScheduler(MpcScheduler s);
  // Fault injection (realtime scheduler): the worker sleeps this long before its next solve (M8 tests).
  void injectWorkerStall(double seconds) { stall_s_.store(seconds, std::memory_order_release); }
  // Realtime scheduler: pin the MPC worker thread to this CPU (pthread affinity of our own thread; unprivileged).
  // -1: no pinning. Call before setScheduler().
  void setWorkerCpu(int cpu) { worker_cpus_ = cpu >= 0 ? std::vector<int>{cpu} : std::vector<int>{}; }
  // The MPC worker may run on these CPUs only (any of them; D-071: on a hybrid CPU the scheduler may keep it on the slower
  // cores). Empty: no restriction.
  void setWorkerCpus(std::vector<int> cpus) { worker_cpus_ = std::move(cpus); }
  // Fault injection (D-043): the next kinematic touchdown of `side` is accepted `seconds` after it is first detected
  // (a late detection: the foot is on the ground, the WBC keeps it swinging); or the next swing of `side` is declared
  // touched down as soon as the planner accepts touchdowns (phase >= touchdown_window), wherever the foot is (a
  // premature detection: early touchdown in the air).
  void injectTouchdownDelay(int side, double seconds) {
    td_delay_s_[static_cast<std::size_t>(side)] = seconds;
    td_delay_until_[static_cast<std::size_t>(side)] = 0.0;
  }
  void injectEarlyTouchdown(int side) { early_td_[static_cast<std::size_t>(side)] = true; }
  bool contact_adaptation = true;        // false: the pre-review behaviour (mismatches counted only; comparisons)
  // Recovery stepping (D-044; [recovery] section).
  struct RecoveryStepSettings {
    bool enabled = true;
    double margin = 0.005;     // [m] the DCM must be this far beyond the support polygon to trigger a step
    double max_step = 0.35;    // [m] largest displacement of the stepping foot
    double min_width = 0.12;   // [m] lateral distance kept between the feet (heading frame; no crossing)
    double t_swing = 0.25;     // [s] recovery swing duration (0.20 s fails even unperturbed)
    double lift_delay = 0.05;  // [s] from the trigger to lift-off (unload)
  } recovery;
  double mismatch_bound_contact = 0.32;  // [s] type A bound (max_late + policy_delay; set from the config)
  double mismatch_bound_swing = 0.06;    // [s] type B bound (policy_delay + 2 MPC periods)
  double contact_loss_height = 0.015;    // [m] a contact foot this much above the other (double support): lifted
  double late_touchdown_height = 0.005;  // [m] touchdown height criterion once a touchdown is late (D-046; 1.5 mm before)
  // Standing re-anchor (D-049): while standing, both stance anchors and footholds follow the common (mean) displacement
  // of the estimated soles in the ground plane with this time constant (0: off), at most standing_reanchor_max_rate.
  // Horizontal position is unobservable (D-047/D-048): references fixed in a drifting estimate frame let the true CoM
  // leave the support; differential motion (a foot creeping) is still resisted by the contact position hold.
  double standing_reanchor_tau = 1.0;        // [s]
  double standing_reanchor_max_rate = 0.01;  // [m/s]
  // Fault injection: the next `ticks` MPC plans are corrupted before the gate (mpc::PlanFault; D-041). Lockstep:
  // applied directly; realtime: handed to the worker, which owns the MPC.
  void injectPlanFault(mpc::PlanFault f, int ticks);

  const MpcWbcStatus& status() const { return st_; }
  wbc::WholeBodyController& wbc() { return *wbc_; }
  const planning::GaitPlanner& planner() const { return planner_; }
  const mpc::CentroidalMpc& mpc() const { return *mpc_; }  // lockstep only (the worker owns it in realtime)
  mpc::CentroidalMpc& mpc() { return *mpc_; }              // diagnostics, lockstep only
  const mpc::MpcPolicy& activePolicy() const { return active_; }
  // Per-foot contact confidence for the state estimator (contact set, touchdown ramp, unload window; D-040).
  const std::array<double, 2>& contactConfidence() const { return confidence_.value; }

  bool shadow = false;
  // Diagnostics (D-047; simulation only, never operational): alternative states for single consumers. When set, the
  // MPC's measured state (diag_mpc_state) or the kinematic touchdown / contact-loss detection (diag_contact_state)
  // use that state instead of update()'s, which the WBC keeps. The pointee must stay valid during update().
  const common::RobotState* diag_mpc_state = nullptr;
  const common::RobotState* diag_contact_state = nullptr;
  // Diagnostics (D-047): the WBC's pelvis orientation reference is the absolute one of the recovery references (the
  // planner's heading, the initial tilt) instead of the policy's orientation (which starts at the measured state).
  bool diag_absolute_base_reference = false;
  // Diagnostics (D-036): use only part of the policy. references: CoM position/velocity, pelvis orientation and
  // rate, angular momentum, joint posture; feedforward: CoM acceleration, angular momentum rate, wrenches.
  bool use_policy_references = true, use_policy_feedforward = true;
  double settle_time = 0.5;            // [s] anchors re-captured on the settled feet
  int max_reuse = 5;                   // ticks
  // Own fallback (joint PD hold of the initial posture) after max_reuse failed ticks. Off when a safety
  // supervisor is in the loop: the supervisor then decides (joint hold only in double support, D-035);
  // the controller keeps reusing its last valid torque and reports the failure.
  bool own_fallback = true;

 private:
  void detectTouchdown(const common::RobotState& state, std::array<bool, 2>& touch, std::array<pinocchio::SE3, 2>& soles);
  void applyGaitEvents(const planning::GaitEvents& ev);
  void setPolicyReferences(double t);
  void setSwingReferences(double t);
  void tickReferences(double t, const common::RobotState& state);

  const model::RobotModel& robot_;
  pinocchio::Data fk_;
  std::unique_ptr<wbc::WholeBodyController> wbc_;
  std::unique_ptr<mpc::CentroidalMpc> mpc_;
  planning::GaitPlanner planner_;
  mpc::PolicySampler sampler_;
  // Published policies waiting for their availability time t0 + policy_delay (lockstep model of the
  // policy latency; a fixed ring, no allocation). The most recent available one becomes active.
  static constexpr int kPendingSlots = 4;
  mpc::MpcPolicy active_;
  std::array<mpc::MpcPolicy, kPendingSlots> pending_;
  std::array<double, kPendingSlots> pending_at_{};
  std::array<bool, kPendingSlots> pending_used_{};
  std::array<std::uint64_t, kPendingSlots> pending_seq_{};       // request sequence number (D-053)
  std::array<std::int64_t, kPendingSlots> pending_request_ns_{};  // request time, monotonic (D-053)
  std::vector<int> worker_cpus_;
  // Realtime scheduler: inputs to and outputs from the MPC worker (preallocated slots).
  struct MpcInput {
    std::uint64_t seq = 0;
    std::int64_t request_ns = 0, request_published_ns = 0;  // monotonic (D-053)
    bool initialize = false;
    double t = 0.0;
    Eigen::VectorXd q, v;
    planning::GaitPlanner planner;
  };
  struct MpcOutput {
    std::uint64_t seq = 0;
    std::uint64_t skipped_inputs = 0;  // inputs the worker never took before this one
    double t0 = 0.0;
    bool published = false;
    std::int64_t request_ns = 0, request_published_ns = 0, worker_start_ns = 0, solve_done_ns = 0, output_published_ns = 0;
    int cpu_start = -1, cpu_end = -1;
    mpc::MpcTickInfo info;
    mpc::MpcPolicy policy;
  };
  void workerLoop();
  void collectWorkerOutput(double t);
  MpcScheduler scheduler_ = MpcScheduler::Lockstep;
  std::unique_ptr<common::TripleBuffer<MpcInput>> in_;
  std::unique_ptr<common::TripleBuffer<MpcOutput>> out_;
  std::thread worker_;
  std::atomic<bool> stop_{false};
  std::atomic<double> stall_s_{0.0};
  std::atomic<int> fault_kind_{0}, fault_ticks_{0};
  std::uint64_t input_seq_ = 0, last_taken_seq_ = 0;
  std::uint64_t worker_last_seq_ = 0;  // worker thread only
  int freePendingSlot();
  void activateDuePolicies(double t);
  void publishPending(int slot, double t);
  void lockstepTiming(std::int64_t request_ns, int slot);
  double mpc_start_ = 1.0, mpc_period_ = 0.02, policy_delay_ = 0.02, next_mpc_ = 0.0, unload_time_ = 0.1;
  double max_lateness_ = 0.08;  // [s] mpc.max_policy_lateness (D-053; default policy_validity - policy_delay)
  bool allow_unpinned_pool_ = false;  // mpc.allow_unpinned_pool (realtime pool without helper CPUs; experiments only)
  double recovery_start_ = 0.0;
  double stale_since_ = -1.0;  // [s] start of the current stale streak (< 0: none)
  std::array<double, 2> mismatch_since_{{-1.0, -1.0}};
  std::array<bool, 2> contact_lost_{{false, false}};
  std::array<int, 2> lift_ticks_{{0, 0}};
  std::array<int, 2> late_ticks_{{0, 0}};  // late-touchdown detection (D-046)
  std::array<double, 2> td_delay_s_{{0.0, 0.0}}, td_delay_until_{{0.0, 0.0}};  // injected touchdown-detection delay
  std::array<bool, 2> early_td_{{false, false}};
  void contactLossAndRecontact(double t, const std::array<bool, 2>& touch, const std::array<pinocchio::SE3, 2>& soles);
  void recoveryStep(double t, const common::RobotState& state);
  void standingReanchor(double t);
  void holdCapturability(const common::RobotState& state);
  bool policyMismatch(double t);  // false: the policy is refused (mismatch beyond its bound)
  bool adapt_feedforward_ = false;
  double now_ = 0.0;
  void recoveryReferences(double t);
  bool mpc_started_ = false, anchors_settled_ = false;
  planning::GaitMode gait_mode_ = planning::GaitMode::Stand;
  Eigen::Vector3d gait_cmd_ = Eigen::Vector3d::Zero();
  // Tasks
  wbc::ComTask* com_ = nullptr;
  wbc::FrameOrientationTask* base_ = nullptr;
  wbc::MomentumTask* am_ = nullptr;
  wbc::PostureTask* posture_ = nullptr;
  wbc::PostureTask* arms_ = nullptr;
  wbc::JointLimitRecoveryTask* joint_recovery_ = nullptr;  // D-051
  wbc::TorqueTask* torque_rate_ = nullptr;  // D-054 torque continuity (inactive with weight 0)
  std::array<int, model::RobotModel::kNj> leg_of_joint_{};  // 0 left, 1 right, -1 not a leg joint
  std::array<wbc::FramePositionTask*, 2> swing_pos_{{nullptr, nullptr}};
  std::array<wbc::FrameOrientationTask*, 2> swing_ori_{{nullptr, nullptr}};
  std::array<wbc::WrenchTask*, 2> wrench_{{nullptr, nullptr}}, unload_{{nullptr, nullptr}};
  std::array<Eigen::VectorXd, 2> wrench_weight_;  // configured weights (D-043: zeroed during a type-B mismatch)
  std::vector<int> arm_joints_;
  // Standing references (initial state) and failure handling
  Eigen::Vector3d com0_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d base_R0_ = Eigen::Matrix3d::Identity();
  Eigen::VectorXd q0_, arm_q0_, last_tau_;
  bool have_last_ = false;
  std::array<int, 2> touch_ticks_{{0, 0}};
  double kp_hold_ = 300.0, kd_hold_ = 5.0;
  MpcWbcStatus st_;
  ContactConfidence confidence_;
  std::array<double, 2> unload_fraction_{{1.0, 1.0}};
  double last_t_ = -1.0;
};

}  // namespace hc::controllers
