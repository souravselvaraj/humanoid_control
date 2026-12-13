// Kinematic-centroidal MPC runner (D-021): O1 = SQP with equality projection over HPIPM, full-step RTI
// (one iteration per tick), the publication gate, receding-horizon warm start, and the rejection policy:
//   published tick: plan -> policy (t0 = t), then the guess is shifted by one stage;
//   rejected tick (solver status or gate): nothing is published (the previous policy stays in force until
//   its validity expires); the NEXT tick re-seeds the guess at its own fresh measurement with the
//   references (re-seeding at the rejected tick's state would linearize one period behind) and may take
//   iterations_after_reject iterations.
// Each tick configures every stage from the gait planner sampled at t + k dt: contact mode, footholds,
// swing targets, state reference (CoM -> base, heading, nominal joints) and the gravity-compensating
// input reference for the stage's contact mode. MPC period == stage length dt (exact shift).
// Not real-time safe (allocates in diagnostics); it runs in the MPC thread (M8) or in lockstep (sim).
#pragma once

#include "humanoid_interface/centroidal_ocp.hpp"
#include "humanoid_mpc/plan_gate.hpp"
#include "humanoid_mpc/policy.hpp"
#include "humanoid_optimization/ocp/sqp_solver.hpp"
#include "humanoid_planning/gait_planner.hpp"

#include <pinocchio/multibody/data.hpp>

#include <array>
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
  double policy_validity = 0.1;      // [s] after t0 (<= N dt)
  double unload_time = 0.0;          // [s] normal-force ramp to zero before a planned lift-off (0: off)
  bool lip_input_reference = true;   // input reference from the plan's CoM acceleration and ZMP (D-033)
  GateSettings gate;
};

struct MpcTickInfo {
  bool published = false;
  const char* reason = "";           // rejection reason: "solver" or the gate's criterion
  ocp::SqpStatus status = ocp::SqpStatus::IterationLimit;
  int iterations = 0;
  bool reseeded = false;             // the guess was re-seeded at this tick's measurement (previous tick rejected)
  double solve_us = 0.0;             // SQP (evaluation, QP) [us]
  double total_us = 0.0;             // configuration + SQP + gate + publication [us]
  double stationarity = 0.0, primal = 0.0;
  PlanGate gate;
};

class CentroidalMpc {
 public:
  // q_nominal: the joint posture reference (its joints are used; base pose comes from the planner).
  CentroidalMpc(const model::RobotModel& robot, const Eigen::VectorXd& q_nominal, MpcSettings settings);
  ~CentroidalMpc();

  // MPC state x = (h_G / m, q) from a configuration and velocity (Pinocchio conventions, LOCAL base velocity).
  void measuredState(const Eigen::VectorXd& q, const Eigen::VectorXd& v, Eigen::VectorXd& x);
  // First solve (cold start from the references, cold_start_iterations; not real time).
  MpcTickInfo initialize(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v, const planning::GaitPlanner& plan, MpcPolicy& out);
  // One real-time iteration at time t from the measured (q, v).
  MpcTickInfo update(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v, const planning::GaitPlanner& plan, MpcPolicy& out);

  const CentroidalOcp& ocp() const { return *ocp_; }
  const MpcSettings& settings() const { return s_; }
  MpcPolicy makePolicy() const;      // allocated for this MPC's dimensions
  const Eigen::VectorXd& lastMeasuredState() const { return x_; }

 private:
  void configure(double t, const planning::GaitPlanner& plan);
  void stateReference(const planning::PlanSample& ps, Eigen::VectorXd& x_ref) const;
  MpcTickInfo solveAndPublish(double t, int iterations, MpcPolicy& out);

  const model::RobotModel& robot_;
  MpcSettings s_;
  std::unique_ptr<CentroidalOcp> ocp_;
  std::unique_ptr<ocp::SqpSolver> solver_;
  pinocchio::Data data_;
  Eigen::VectorXd q_nominal_, x_, x_ref_;
  Eigen::Vector3d com_minus_base_;   // standing CoM minus base position (base frame = heading frame)
  std::vector<Eigen::VectorXd> xs_, us_;
  std::vector<std::array<bool, 2>> guess_stance_;
  bool reseed_ = false;              // the previous tick was rejected
};

}  // namespace hc::mpc
