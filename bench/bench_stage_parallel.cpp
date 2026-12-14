// Isolated stage-parallel evaluation of the G1 kinematic-centroidal OCP (D-053): the stage-local phases of one SQP
// iteration on a persistent worker pool with 1..4 participants, and the whole warm 1-iteration solve, per call.
// Problem: N = 25 stages, double support with a right-foot swing over stages 6..15 (so stages differ in cost), state
// perturbed from the standing reference (seeded), gravity-compensating inputs. No MuJoCo, no WBC, no concurrent load.
// Usage: bench_stage_parallel [reps (2000)] [cpus "3,4,5,2" (caller first; empty: unpinned)] [hold 1|0]
#include "humanoid_common/worker_pool.hpp"
#include "humanoid_interface/centroidal_ocp.hpp"
#include "humanoid_optimization/ocp/sqp_solver.hpp"
#include "timing.hpp"

#include <pinocchio/algorithm/frames.hpp>

#include <chrono>
#include <cstdio>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <pthread.h>
#include <sched.h>

using namespace hc;
using Eigen::VectorXd;

int main(int argc, char** argv) {
  const int reps = argc > 1 ? std::stoi(argv[1]) : 2000;
  std::vector<int> cpus;
  if (argc > 2) {
    const std::string s = argv[2];
    for (std::size_t a = 0; a < s.size();) {
      const std::size_t b = std::min(s.find(',', a), s.size());
      if (b > a) cpus.push_back(std::stoi(s.substr(a, b - a)));
      a = b + 1;
    }
  }
  const bool hold = argc > 3 ? std::stoi(argv[3]) != 0 : true;
  if (!cpus.empty()) {
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpus[0], &set);
    pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
  }
  const model::RobotModel robot(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  const auto& m = robot.model();
  const VectorXd q = robot.standingConfiguration(-0.25, 0.5, 0.2);
  pinocchio::Data d(m);
  pinocchio::framesForwardKinematics(m, d, q);
  mpc::CentroidalOcp ocp(robot, mpc::CentroidalSettings{});
  ocp.setAnchor(model::Side::Left, d.oMf[robot.soleFrame(model::Side::Left)]);
  ocp.setAnchor(model::Side::Right, d.oMf[robot.soleFrame(model::Side::Right)]);
  const VectorXd x_ref = mpc::CentroidalOcp::stateFromConfiguration(q);
  ocp.setStateReference(x_ref);
  const int N = ocp.horizon();
  for (int k = 0; k <= N; ++k) {
    const bool swing = k >= 6 && k <= 15;
    ocp.setStance(k, true, !swing);
    if (swing) ocp.setSwingReference(k, model::Side::Right, 0.03, 0.0);
    if (k < N) ocp.setInputReference(k, ocp.referenceInput(x_ref, true, !swing));
  }
  std::mt19937 rng(7);
  std::normal_distribution<double> n01(0.0, 1.0);
  std::vector<VectorXd> xs0(static_cast<std::size_t>(N + 1), x_ref), us0(static_cast<std::size_t>(N));
  for (int k = 0; k <= N; ++k) {
    auto& x = xs0[static_cast<std::size_t>(k)];
    for (int i = 0; i < 6; ++i) x(i) += 0.02 * n01(rng);
    for (int i = 6; i < 9; ++i) x(i) += 0.005 * n01(rng);
    for (int i = 13; i < x.size(); ++i) x(i) += 0.01 * n01(rng);
  }
  for (int k = 0; k < N; ++k) us0[static_cast<std::size_t>(k)] = ocp.inputReference(k);
  std::printf("# bench_stage_parallel (D-053): N %d, reps %d, cpus %s, hold %d\n", N, reps, argc > 2 ? argv[2] : "unpinned", hold);
  std::printf("threads | evaluate all stages, derivatives: median P99 [us] | evaluate, values only | warm solve (1 iteration, no final "
              "linearization): median P99 [us] | speed-up of the solve\n");
  double solve_serial = 0.0;
  for (int threads = 1; threads <= 4; ++threads) {
    std::vector<int> helpers;
    if (cpus.size() >= static_cast<std::size_t>(threads)) helpers.assign(cpus.begin() + 1, cpus.begin() + threads);
    common::WorkerPool pool(threads, 200.0, helpers);
    std::vector<ocp::StageEvaluation> ev(static_cast<std::size_t>(N + 1));
    for (int k = 0; k <= N; ++k)
      ev[static_cast<std::size_t>(k)].allocate(ocp.structure(k), k < N ? mpc::CentroidalOcp::kNxq : 0, k < N ? mpc::CentroidalOcp::kNx : 0);
    const VectorXd u_term = VectorXd::Zero(0);
    std::vector<double> t_der, t_val, t_solve;
    for (bool deriv : {true, false}) {
      auto body = [&](int k) {
        const auto ks = static_cast<std::size_t>(k);
        ocp.evaluate(k, xs0[ks], k < N ? us0[ks] : u_term, deriv, ev[ks]);
      };
      for (int r = 0; r < reps + 50; ++r) {
        if (hold) pool.hold();
        const auto t0 = std::chrono::steady_clock::now();
        pool.run(N + 1, body);
        const double ns = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count();
        if (hold) pool.release();
        if (r >= 50) (deriv ? t_der : t_val).push_back(ns);
      }
    }
    ocp::SqpSolver solver(ocp, qp::HpipmMode::Balance, 10, 100, ocp::QpStrategy::ProjectEqualities);
    if (threads > 1) solver.setWorkerPool(&pool);
    ocp::SqpSettings ss;
    ss.max_iterations = 1;
    ss.line_search = false;
    ss.final_linearization = false;
    for (int r = 0; r < reps / 4 + 10; ++r) {
      std::vector<VectorXd> xs = xs0, us = us0;
      if (hold) pool.hold();
      const auto t0 = std::chrono::steady_clock::now();
      const ocp::SqpResult res = solver.solve(xs0[0], xs, us, ss);
      const double ns = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count();
      if (hold) pool.release();
      if (res.status != ocp::SqpStatus::IterationLimit) std::printf("  solve status %s\n", ocp::toString(res.status));
      if (r >= 10) t_solve.push_back(ns);
    }
    const auto a = bench::summarize(t_der), b = bench::summarize(t_val), c = bench::summarize(t_solve);
    if (threads == 1) solve_serial = c.median_us;
    std::printf("%d | %.0f %.0f | %.0f %.0f | %.0f %.0f | %.2fx\n", threads, a.median_us, a.p99_us, b.median_us, b.p99_us, c.median_us, c.p99_us,
                solve_serial / c.median_us);
  }
  return 0;
}
