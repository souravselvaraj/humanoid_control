// Reusable WBC tasks (MATHEMATICS §11): a task is a linear residual r(z) = A z - b on the decision vector
// z = [a; lambda_1..k (active contacts); tau] with a weight. It knows nothing about priorities in the solver
// or the QP backend: the controller groups tasks by `level` (hierarchical mode) or puts all into one level
// (weighted mode). Tasks can be (de)activated and moved between levels at run time.
#pragma once

#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

#include <Eigen/Core>

#include <algorithm>
#include <string>
#include <vector>

namespace hc::wbc {

// Everything tasks need for one tick, computed once by the controller (Pinocchio LOCAL base velocity,
// frame quantities in LOCAL_WORLD_ALIGNED: world axes at the frame origin; spatial vectors [lin; ang]).
struct WbcState {
  const pinocchio::Model* model = nullptr;
  pinocchio::Data* data = nullptr;  // kinematics, Jacobians, M, b, CoM, centroidal map are up to date
  Eigen::VectorXd q, v;
  int nv = 0, nj = 0;
  // Layout of z.
  int nz = 0, tau_offset = 0;
  int nz_max = 0;                   // nz with every contact active: task matrices are allocated once at this width
  std::vector<int> contact_offset;  // per contact: column of its wrench in z, or -1 if inactive
  std::vector<int> contact_dim;     // 6 (surface) or 3 (point)
  double t = 0.0;                   // controller time [s] (reference evaluation)
};

class Task {
 public:
  Task(std::string name, int dim) : name_(std::move(name)), dim_(dim) { weight = Eigen::VectorXd::Ones(dim); }
  virtual ~Task() = default;
  // Fill A (its first nz columns; dim x nz_max storage) and b (dim) for the current state. Called only if active;
  // an inactive task contributes zero rows (its level keeps its size: no re-allocation, D-045).
  virtual void update(const WbcState& s) = 0;
  const std::string& name() const { return name_; }
  int dim() const { return dim_; }

  // Allocate A (dim x nz_max) and b once (WholeBodyController::prewarm): a task first activated later does not
  // allocate in the control loop (D-045).
  void reserve(int nz_max) {
    if (A.rows() != dim_ || A.cols() < nz_max) A.setZero(dim_, nz_max);
    if (b.size() != dim_) b.setZero(dim_);
  }

  int level = 1;             // priority (1 = highest); ignored in weighted mode
  Eigen::VectorXd weight;    // diagonal weight W (per row, >= 0); a row with weight 0 is ignored
  bool active = true;
  Eigen::MatrixXd A;
  Eigen::VectorXd b;
  // Diagnostic (strict hierarchy with LexSettings::refine_max_iter > 0): |A (z_one-shot - z)| of this task's
  // rows at the last solve, in the task's physical units: the regularization bias the refinement removed.
  double refine_shift = 0.0;

 protected:
  void resize(const WbcState& s) {
    const int cols = std::max(s.nz, s.nz_max);  // allocated once at the widest contact pattern (D-045)
    if (A.rows() != dim_ || A.cols() < cols) A.resize(dim_, cols);
    A.leftCols(s.nz).setZero();
    if (b.size() != dim_) b.resize(dim_);
  }

 private:
  std::string name_;
  int dim_;
};

}  // namespace hc::wbc
