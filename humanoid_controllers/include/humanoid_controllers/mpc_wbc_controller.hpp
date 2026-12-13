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
#include "humanoid_common/types.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mpc/centroidal_mpc.hpp"
#include "humanoid_mpc/policy.hpp"
#include "humanoid_planning/gait_planner.hpp"
#include "humanoid_wbc/tasks.hpp"
#include "humanoid_wbc/whole_body_controller.hpp"

#include <pinocchio/multibody/data.hpp>

#include <array>
#include <memory>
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
  long mismatch_ticks = 0;             // policy contact mode at t differs from the WBC contact set
  double policy_age = 0.0;             // t - t0 of the active policy [s]
  mpc::PolicySample sample;            // policy sample of this tick (valid if policy_ok)
  // Gait
  int steps = 0;
  bool late_touchdown_timeout = false;
  // Tracking
  Eigen::Vector3d com_ref = Eigen::Vector3d::Zero(), com = Eigen::Vector3d::Zero();
  double orientation_error = 0.0;
  std::array<Eigen::Vector3d, 2> swing_ref{{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()}};
  std::array<Eigen::Vector3d, 2> sole{{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()}};
};

class MpcWbcController {
 public:
  // cfg: a WBC configuration (wbc.*, task.*) merged with mpc.conf (mpc.*, gait.*, task.wrench.*).
  MpcWbcController(const model::RobotModel& robot, const common::Config& cfg, const Eigen::VectorXd& q_nominal);
  ~MpcWbcController();
  void initialize(const common::RobotState& state);
  const wbc::WbcOutput& update(double t, const common::RobotState& state, common::MotorCommand& cmd);
  // Gait command (applied by the planner at its next opportunity).
  void setGait(planning::GaitMode mode, double vx = 0.0, double vy = 0.0, double wz = 0.0);

  const MpcWbcStatus& status() const { return st_; }
  wbc::WholeBodyController& wbc() { return *wbc_; }
  const planning::GaitPlanner& planner() const { return planner_; }
  const mpc::CentroidalMpc& mpc() const { return *mpc_; }
  const mpc::MpcPolicy& activePolicy() const { return active_; }

  bool shadow = false;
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
  int freePendingSlot();
  void activateDuePolicies(double t);
  void publishPending(int slot, double t);
  double mpc_start_ = 1.0, mpc_period_ = 0.02, policy_delay_ = 0.02, next_mpc_ = 0.0, unload_time_ = 0.1;
  bool mpc_started_ = false, anchors_settled_ = false;
  planning::GaitMode gait_mode_ = planning::GaitMode::Stand;
  Eigen::Vector3d gait_cmd_ = Eigen::Vector3d::Zero();
  // Tasks
  wbc::ComTask* com_ = nullptr;
  wbc::FrameOrientationTask* base_ = nullptr;
  wbc::MomentumTask* am_ = nullptr;
  wbc::PostureTask* posture_ = nullptr;
  wbc::PostureTask* arms_ = nullptr;
  std::array<wbc::FramePositionTask*, 2> swing_pos_{{nullptr, nullptr}};
  std::array<wbc::FrameOrientationTask*, 2> swing_ori_{{nullptr, nullptr}};
  std::array<wbc::WrenchTask*, 2> wrench_{{nullptr, nullptr}}, unload_{{nullptr, nullptr}};
  std::vector<int> arm_joints_;
  // Standing references (initial state) and failure handling
  Eigen::Vector3d com0_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d base_R0_ = Eigen::Matrix3d::Identity();
  Eigen::VectorXd q0_, arm_q0_, last_tau_;
  bool have_last_ = false;
  std::array<int, 2> touch_ticks_{{0, 0}};
  double kp_hold_ = 300.0, kd_hold_ = 5.0;
  MpcWbcStatus st_;
};

}  // namespace hc::controllers
