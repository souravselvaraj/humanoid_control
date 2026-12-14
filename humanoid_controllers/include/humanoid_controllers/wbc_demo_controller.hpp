// WBC demonstrations without the MPC (M4): independently generated references for standing behaviours,
// run by the whole-body controller on a RobotState (ground truth or estimated; the source is recorded).
// Output: pure feed-forward joint torques (kp = kd = 0), so the commanded torque is the WBC torque.
//
// Failure handling (bounded): a tick whose WBC result is not usable reuses the last valid torque for at
// most `max_reuse` ticks, then switches to the joint PD hold of the initial posture (the M3 fixture). Every
// such tick is counted; nothing is hidden.
#pragma once

#include "humanoid_common/config.hpp"
#include "humanoid_common/types.hpp"
#include "humanoid_controllers/contact_confidence.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_wbc/tasks.hpp"
#include "humanoid_wbc/whole_body_controller.hpp"

#include <pinocchio/multibody/data.hpp>

#include <Eigen/Core>

#include <array>
#include <memory>
#include <string>

namespace hc::controllers {

enum class Demo { Stand, Squat, ShiftForward, ShiftLateral, Arms, SingleLeg, StepInPlace };
Demo demoFromString(const std::string& s);  // stand | squat | shift_x | shift_y | arms | single_leg | step
const char* toString(Demo d);

struct DemoStatus {
  bool wbc_ok = false, fallback = false;
  int reused = 0;                     // consecutive ticks on a reused torque
  long wbc_failures = 0, fallback_ticks = 0;
  bool contact[2] = {true, true};     // left, right active in the WBC
  std::string phase;
  int step_count = 0;
  bool touchdown_late = false;        // a touchdown took longer than 0.5 s to establish
  Eigen::Vector3d com_ref = Eigen::Vector3d::Zero(), com = Eigen::Vector3d::Zero();
  Eigen::Vector3d swing_ref = Eigen::Vector3d::Zero(), swing = Eigen::Vector3d::Zero();
  double orientation_error = 0.0;     // |log3(R_ref R^T)| of the pelvis [rad]
};

class WbcDemoController {
 public:
  WbcDemoController(const model::RobotModel& robot, const common::Config& cfg, Demo demo);
  // Capture the references (CoM, pelvis orientation, posture, foot poses) at the initial state.
  void initialize(const common::RobotState& state);
  // One control tick at time t: fills cmd (pure torque); returns the WBC output of this tick.
  const wbc::WbcOutput& update(double t, const common::RobotState& state, common::MotorCommand& cmd);
  const DemoStatus& status() const { return st_; }
  wbc::WholeBodyController& wbc() { return *wbc_; }
  // Per-foot contact confidence for the state estimator (contact set and touchdown ramp; D-040).
  const std::array<double, 2>& contactConfidence() const { return confidence_.value; }

  int max_reuse = 5;          // ticks (10 ms at 500 Hz)
  bool own_fallback = true;   // see MpcWbcController::own_fallback (off with a safety supervisor)
  double settle_time = 0.5;   // [s] the stance anchors are re-captured on the settled, loaded feet

 private:
  void references(double t, const common::RobotState& state);
  void setSupport(bool left, bool right);
  void swingTo(int side, const Eigen::Vector3d& p, const Eigen::Vector3d& v, const Eigen::Vector3d& a);
  void comTo(const Eigen::Vector3d& p, const Eigen::Vector3d& v, const Eigen::Vector3d& a);
  double soleHeight(const common::RobotState& state, int side);
  double groundHeight(const common::RobotState& state, int stance);  // flat ground: the stance sole's height

  const model::RobotModel& robot_;
  Demo demo_;
  pinocchio::Data fk_;  // forward kinematics for phase logic (touchdown)
  std::unique_ptr<wbc::WholeBodyController> wbc_;
  wbc::ComTask* com_ = nullptr;
  wbc::FrameOrientationTask* base_ = nullptr;
  wbc::PostureTask* posture_ = nullptr;
  wbc::PostureTask* arms_ = nullptr;
  wbc::TorqueTask* torque_rate_ = nullptr;  // D-054 torque continuity (inactive with weight 0)
  wbc::WrenchTask* wrench_rate_[2] = {nullptr, nullptr};  // D-054 contact-wrench continuity (inactive with weight 0)
  std::array<Eigen::Matrix<double, 6, 1>, 2> last_wrench_{};
  bool have_last_wrench_ = false;
  wbc::FramePositionTask* swing_pos_[2] = {nullptr, nullptr};
  wbc::FrameOrientationTask* swing_ori_[2] = {nullptr, nullptr};
  wbc::WrenchTask* unload_[2] = {nullptr, nullptr};
  Eigen::Vector3d com0_, foot0_[2], shift_from_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d base_R0_, foot_R0_[2];
  Eigen::VectorXd q0_, arm_q0_;
  std::vector<int> arm_joints_;
  Eigen::VectorXd last_tau_;
  bool have_last_ = false;
  ContactConfidence confidence_;
  double last_t_ = -1.0;
  DemoStatus st_;
  // Single-leg / stepping state machine.
  int swing_side_ = -1;
  double phase_t0_ = 0.0;
  int step_count_ = 0, touch_ticks_ = 0;
  bool anchors_settled_ = false;
  enum class Phase { Stand, Shift, Unload, Lift, Hold, Lower, Settle, ShiftBack, Done } phase_ = Phase::Stand;
  double kd_hold_ = 5.0, kp_hold_ = 300.0;
};

}  // namespace hc::controllers
