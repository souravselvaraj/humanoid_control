// Dense inequality-constrained QP backends (used by the whole-body controller after its equality
// elimination; MATHEMATICS §11):
//
//   minimize 1/2 y' H y + g' y   subject to   l <= C y <= u        (rows with |bound| >= kInf inactive)
//
// Two adapters over already-approved solvers (no new solver): ProxQP dense (augmented Lagrangian,
// Eigen; baseline ISA, see PLAN §6.7 fairness caveat) and HPIPM dense (interior point, BLASFEO AVX2).
// Both re-create their workspaces only when the dimensions change. The caller verifies the result
// independently (constraint violation, optimality is not trusted from the solver status alone).
#pragma once

#include <Eigen/Core>

#include <memory>
#include <string>
#include <vector>

namespace hc::qp {

constexpr double kInf = 1e20;

struct DenseQpInfo {
  bool ok = false;          // solver reports convergence to its tolerances
  int status = -1;          // solver-specific status code
  int iterations = 0;
  bool recreated = false;   // workspaces re-created this call (dimension change)
  double solve_us = 0.0;
};

struct DenseQpSettings {
  double tol = 1e-9;        // absolute tolerance on primal and dual residuals (both backends)
  int max_iter = 200;
  int hpipm_mode = 2;       // HPIPM IPM mode: 0 SPEED_ABS, 1 SPEED, 2 BALANCE, 3 ROBUST (ignored by ProxQP)
};

class DenseQpBackend {
 public:
  virtual ~DenseQpBackend() = default;
  // y: on input an initial guess (used if the backend warm-starts), on output the solution.
  virtual DenseQpInfo solve(const Eigen::MatrixXd& H, const Eigen::VectorXd& g, const Eigen::MatrixXd& C, const Eigen::VectorXd& l,
                            const Eigen::VectorXd& u, Eigen::VectorXd& y) = 0;
  virtual const char* name() const = 0;
};

class ProxQpDenseBackend final : public DenseQpBackend {
 public:
  explicit ProxQpDenseBackend(DenseQpSettings s = {});
  ~ProxQpDenseBackend() override;
  DenseQpInfo solve(const Eigen::MatrixXd& H, const Eigen::VectorXd& g, const Eigen::MatrixXd& C, const Eigen::VectorXd& l,
                    const Eigen::VectorXd& u, Eigen::VectorXd& y) override;
  const char* name() const override { return "proxqp-dense"; }

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

class HpipmDenseBackend final : public DenseQpBackend {
 public:
  explicit HpipmDenseBackend(DenseQpSettings s = {});
  ~HpipmDenseBackend() override;
  DenseQpInfo solve(const Eigen::MatrixXd& H, const Eigen::VectorXd& g, const Eigen::MatrixXd& C, const Eigen::VectorXd& l,
                    const Eigen::VectorXd& u, Eigen::VectorXd& y) override;
  const char* name() const override { return "hpipm-dense"; }

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// "proxqp" or "hpipm"; throws on anything else.
std::unique_ptr<DenseQpBackend> makeDenseQpBackend(const std::string& name, DenseQpSettings s = {});

}  // namespace hc::qp
