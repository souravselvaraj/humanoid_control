// M0 CPU microbenchmarks (preliminary; see docs/BENCHMARKS.md for interpretation and limits).
//   1. Dense kernels at MPC block sizes: BLASFEO (panel-major, X64_INTEL_HASWELL / ARMv8 kernels)
//      vs Eigen (baseline-ISA build, see D-007) for C += A B^T and Cholesky.
//   2. Pinocchio per-stage kernels on the G1 23-DoF model: those the centroidal MPC linearization
//      and the WBC will call (FK, centroidal map, frame Jacobians, centroidal derivatives, M, b).
// The process pins itself to one CPU (unprivileged sched_setaffinity) to reduce migration noise.
#include "timing.hpp"

#include <blasfeo_d_aux.h>
#include <blasfeo_d_aux_ext_dep.h>
#include <blasfeo_d_blasfeo_api.h>
#include <blasfeo_target.h>

#include <pinocchio/algorithm/centroidal-derivatives.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <Eigen/Cholesky>
#include <Eigen/Dense>

#include <sched.h>

#include <cstdlib>
#include <random>
#include <string>
#include <vector>

using hc::bench::printRow;
using hc::bench::timeCalls;

namespace {

#if defined(TARGET_X64_INTEL_HASWELL)
constexpr const char* kBlasfeoTarget = "X64_INTEL_HASWELL";
#elif defined(TARGET_ARMV8A_ARM_CORTEX_A76)
constexpr const char* kBlasfeoTarget = "ARMV8A_ARM_CORTEX_A76";
#else
constexpr const char* kBlasfeoTarget = "other";
#endif

constexpr int kWarmup = 2000;
constexpr int kReps = 20000;

void pinToCpu(int cpu) {
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(cpu, &set);
  if (sched_setaffinity(0, sizeof(set), &set) != 0) std::perror("sched_setaffinity");
}

void benchDense(int n) {
  std::mt19937 rng(42);
  std::normal_distribution<double> nd;
  Eigen::MatrixXd A(n, n), B(n, n), C = Eigen::MatrixXd::Zero(n, n);
  for (int i = 0; i < n * n; ++i) { A.data()[i] = nd(rng); B.data()[i] = nd(rng); }
  const Eigen::MatrixXd S = A * A.transpose() + n * Eigen::MatrixXd::Identity(n, n);  // SPD
  const double gemm_flop = 2.0 * n * n * n, chol_flop = n * n * n / 3.0;

  // BLASFEO (panel-major storage, packed once outside the timed region).
  blasfeo_dmat sA, sB, sC, sS, sL;
  blasfeo_allocate_dmat(n, n, &sA);
  blasfeo_allocate_dmat(n, n, &sB);
  blasfeo_allocate_dmat(n, n, &sC);
  blasfeo_allocate_dmat(n, n, &sS);
  blasfeo_allocate_dmat(n, n, &sL);
  blasfeo_pack_dmat(n, n, A.data(), n, &sA, 0, 0);
  blasfeo_pack_dmat(n, n, B.data(), n, &sB, 0, 0);
  blasfeo_pack_dmat(n, n, C.data(), n, &sC, 0, 0);
  blasfeo_pack_dmat(n, n, const_cast<double*>(S.data()), n, &sS, 0, 0);

  const std::string sz = "n=" + std::to_string(n);
  auto s = timeCalls([&] { blasfeo_dgemm_nt(n, n, n, 1.0, &sA, 0, 0, &sB, 0, 0, 1.0, &sC, 0, 0, &sC, 0, 0); },
                     kWarmup, kReps);
  printRow("blasfeo dgemm_nt C+=AB' " + sz, s, gemm_flop / (s.median_us * 1e3));
  s = timeCalls([&] { blasfeo_dpotrf_l(n, &sS, 0, 0, &sL, 0, 0); }, kWarmup, kReps);
  printRow("blasfeo dpotrf_l " + sz, s, chol_flop / (s.median_us * 1e3));

  // Eigen, dynamic-size, preallocated.
  s = timeCalls([&] { C.noalias() += A * B.transpose(); hc::bench::doNotOptimize(C(0, 0)); }, kWarmup, kReps);
  printRow("eigen gemm C+=AB' " + sz, s, gemm_flop / (s.median_us * 1e3));
  Eigen::LLT<Eigen::MatrixXd> llt(n);
  s = timeCalls([&] { llt.compute(S); hc::bench::doNotOptimize(llt.matrixLLT()(0, 0)); }, kWarmup, kReps);
  printRow("eigen LLT " + sz, s, chol_flop / (s.median_us * 1e3));

  // Correctness of the BLASFEO factor: || L L' - S ||_F / || S ||_F.
  Eigen::MatrixXd L(n, n);
  blasfeo_unpack_dmat(n, n, &sL, 0, 0, L.data(), n);
  L = L.triangularView<Eigen::Lower>();
  const double rel = (L * L.transpose() - S).norm() / S.norm();
  if (rel > 1e-12) std::printf("  WARNING: blasfeo dpotrf relative residual %.3e\n", rel);

  blasfeo_free_dmat(&sA);
  blasfeo_free_dmat(&sB);
  blasfeo_free_dmat(&sC);
  blasfeo_free_dmat(&sS);
  blasfeo_free_dmat(&sL);
}

// Random configuration: base position in [-1,1]^3, uniformly random unit quaternion, joints
// uniform within the URDF limits. (pinocchio::randomConfiguration needs finite free-flyer limits.)
Eigen::VectorXd randomConfiguration(const pinocchio::Model& model, std::mt19937& rng) {
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  Eigen::VectorXd q(model.nq);
  q.head<3>() << u(rng), u(rng), u(rng);
  q.segment<4>(3) = Eigen::Quaterniond::UnitRandom().coeffs();  // (x, y, z, w) as Pinocchio stores it
  for (int i = 7; i < model.nq; ++i) {
    const double lo = model.lowerPositionLimit(i), hi = model.upperPositionLimit(i);
    q(i) = lo + 0.5 * (u(rng) + 1.0) * (hi - lo);
  }
  return q;
}

void benchPinocchio() {
  pinocchio::Model model;
  pinocchio::urdf::buildModel(std::string(HC_ROBOTS_DIR) + "/g1_23dof/g1_23dof_rev_1_0.urdf",
                              pinocchio::JointModelFreeFlyer(), model);
  pinocchio::Data data(model);
  std::mt19937 rng(7);
  std::srand(7);  // Eigen::Quaterniond::UnitRandom uses std::rand
  std::normal_distribution<double> nd;

  constexpr int kConfigs = 64;
  std::vector<Eigen::VectorXd> qs, vs;
  for (int i = 0; i < kConfigs; ++i) {
    qs.push_back(randomConfiguration(model, rng));
    Eigen::VectorXd v(model.nv);
    for (int j = 0; j < model.nv; ++j) v(j) = nd(rng);
    vs.push_back(v);
  }
  const Eigen::VectorXd a = Eigen::VectorXd::Zero(model.nv);
  const auto lf = model.getFrameId("left_ankle_roll_link"), rf = model.getFrameId("right_ankle_roll_link");
  pinocchio::Data::Matrix6x J(6, model.nv), dh_dq(6, model.nv), dhdot_dq(6, model.nv), dhdot_dv(6, model.nv),
      dhdot_da(6, model.nv);
  int idx = 0;
  auto next = [&] { idx = (idx + 1) % kConfigs; return idx; };

  printRow("pin FK+frame placements", timeCalls([&] {
    const int i = next();
    pinocchio::framesForwardKinematics(model, data, qs[static_cast<std::size_t>(i)]);
  }, kWarmup, kReps));
  printRow("pin computeCentroidalMap (A_G)", timeCalls([&] {
    const int i = next();
    pinocchio::computeCentroidalMap(model, data, qs[static_cast<std::size_t>(i)]);
  }, kWarmup, kReps));
  printRow("pin joint Jacobians + 2 foot frame Jacobians", timeCalls([&] {
    const int i = next();
    pinocchio::computeJointJacobians(model, data, qs[static_cast<std::size_t>(i)]);
    pinocchio::updateFramePlacements(model, data);
    J.setZero();
    pinocchio::getFrameJacobian(model, data, lf, pinocchio::LOCAL_WORLD_ALIGNED, J);
    J.setZero();
    pinocchio::getFrameJacobian(model, data, rf, pinocchio::LOCAL_WORLD_ALIGNED, J);
  }, kWarmup, kReps));
  printRow("pin centroidal dynamics derivatives", timeCalls([&] {
    const auto i = static_cast<std::size_t>(next());
    pinocchio::computeCentroidalDynamicsDerivatives(model, data, qs[i], vs[i], a, dh_dq, dhdot_dq, dhdot_dv,
                                                    dhdot_da);
  }, kWarmup, kReps));
  printRow("pin MPC stage bundle (A_G + J + cent.deriv)", timeCalls([&] {
    const auto i = static_cast<std::size_t>(next());
    pinocchio::computeCentroidalMap(model, data, qs[i]);
    pinocchio::computeJointJacobians(model, data, qs[i]);
    pinocchio::updateFramePlacements(model, data);
    pinocchio::getFrameJacobian(model, data, lf, pinocchio::LOCAL_WORLD_ALIGNED, J);
    pinocchio::getFrameJacobian(model, data, rf, pinocchio::LOCAL_WORLD_ALIGNED, J);
    pinocchio::computeCentroidalDynamicsDerivatives(model, data, qs[i], vs[i], a, dh_dq, dhdot_dq, dhdot_dv,
                                                    dhdot_da);
  }, kWarmup, kReps));
  printRow("pin crba (M)", timeCalls([&] {
    pinocchio::crba(model, data, qs[static_cast<std::size_t>(next())], pinocchio::Convention::WORLD);
  }, kWarmup, kReps));
  printRow("pin nonLinearEffects (b)", timeCalls([&] {
    const auto i = static_cast<std::size_t>(next());
    pinocchio::nonLinearEffects(model, data, qs[i], vs[i]);
  }, kWarmup, kReps));
}

}  // namespace

int main(int argc, char** argv) {
  const int cpu = argc > 1 ? std::atoi(argv[1]) : 2;
  pinToCpu(cpu);
  std::printf("# bench_m0_cpu: pinned to CPU %d; BLASFEO target %s; Eigen %d.%d.%d; Pinocchio %s\n", cpu,
              kBlasfeoTarget, EIGEN_WORLD_VERSION, EIGEN_MAJOR_VERSION, EIGEN_MINOR_VERSION, PINOCCHIO_VERSION);
  std::printf("# 'extra' column: GFLOP/s at the median for dense kernels\n");
  hc::bench::printHeader();
  for (int n : {24, 35, 48, 70}) benchDense(n);
  benchPinocchio();
  return 0;
}
