// Nonlinear optimal control problem interface for the minimal SQP (docs/MATHEMATICS.md §4).
//
// A problem provides, per stage k = 0..N:
//   - manifold operations on its state: retraction x (+) dx, inverse x1 (-) x0, and the Jacobian of
//     (-) with respect to a tangent perturbation of its first argument x1;
//   - an evaluation at (x_k, u_k): discrete dynamics F with tangent-space Jacobians, a Gauss-Newton
//     cost model, box constraints and general constraints with time-varying activation masks.
// All dimensions are fixed (NlpStageStructure); masks express mode changes without reallocation.
// Implementations must write into the preallocated StageEvaluation without resizing it.
#pragma once

#include <Eigen/Core>

#include <vector>

namespace hc::ocp {

using Eigen::MatrixXd;
using Eigen::VectorXd;

struct NlpStageStructure {
  int nxq = 0;             // storage size of the state x_k
  int ndx = 0;             // tangent dimension of the state
  int nu = 0;              // input dimension (0 at the terminal stage)
  std::vector<int> idxbu;  // box-constrained input components
  std::vector<int> idxbx;  // box-constrained tangent coordinates (Euclidean coordinates; empty at k = 0)
  int ng = 0;              // general constraint rows lg <= g(x, u) <= ug
  // Soft rows (relaxed with slacks): indices into [box-u | box-x | general] and their penalties.
  std::vector<int> idxs;
  VectorXd Zl, Zu, zl, zu;
};

// Preallocated by the solver from the structure. When `derivatives` is false only f, cost, the
// constraint values (xb, g), bounds and masks are required.
struct StageEvaluation {
  // Dynamics (k < N): F(x, u) in storage form, and tangent Jacobians defined by
  //   F(x (+) dx, u + du) = F(x, u) (+) (Fx dx + Fu du) + o(|dx| + |du|).
  VectorXd f;
  MatrixXd Fx, Fu;
  // Gauss-Newton cost model: value, gradient in tangent coordinates, PSD Hessian approximation.
  double cost = 0.0;
  VectorXd gx, gu;
  MatrixXd Hxx, Huu, Hux;  // Hux is nu x ndx
  // Box constraints: current values of the bounded x coordinates and absolute bounds.
  VectorXd xb, lbx, ubx;
  VectorXd lbu, ubu;
  // General constraints and their Jacobians.
  VectorXd g, lg, ug;
  MatrixXd Gx, Gu;
  // Activation masks (1 active, 0 inactive) per row side.
  VectorXd mask_lbu, mask_ubu, mask_lbx, mask_ubx, mask_lg, mask_ug;

  void allocate(const NlpStageStructure& s, int nxq_next, int ndx_next);
};

class NonlinearOcp {
 public:
  virtual ~NonlinearOcp() = default;
  virtual int horizon() const = 0;  // N
  virtual const NlpStageStructure& structure(int k) const = 0;
  // out = x (+) dx
  virtual void integrate(int k, const VectorXd& x, const VectorXd& dx, VectorXd& out) const = 0;
  // dx = x1 (-) x0, in the tangent space at x0, so that x0 (+) dx = x1.
  virtual void difference(int k, const VectorXd& x0, const VectorXd& x1, VectorXd& dx) const = 0;
  // J = d((x1 (+) e) (-) x0) / de at e = 0  (ndx x ndx).
  virtual void differenceJacobian(int k, const VectorXd& x0, const VectorXd& x1, MatrixXd& J) const = 0;
  virtual void evaluate(int k, const VectorXd& x, const VectorXd& u, bool derivatives, StageEvaluation& out) const = 0;
  // true: evaluate(k), differenceJacobian(k) and integrate/difference of DIFFERENT stages may run concurrently (each stage
  // owns its scratch), so the solver may use a worker pool for them (D-053). Default: serial only.
  virtual bool parallelStages() const { return false; }
};

}  // namespace hc::ocp
