#include "humanoid_wbc/whole_body_controller.hpp"

#include "humanoid_contact/wrench_cone.hpp"

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/spatial/explog.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>

namespace hc::wbc {

namespace {
double usSince(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
}
constexpr double kGravity = 9.81;
LexicographicSolver::BackendFactory backendFactory(const WbcSettings& s) {
  if (s.backend_factory) return s.backend_factory;
  return [name = s.backend, qp = s.qp] { return qp::makeDenseQpBackend(name, qp); };
}
}  // namespace

WholeBodyController::WholeBodyController(const model::RobotModel& robot, WbcSettings settings)
    : robot_(robot), s_(settings), data_(robot.model()), factory_(backendFactory(settings)), lex_(settings.lex) {
  const auto& m = robot_.model();
  state_.model = &m;
  state_.data = &data_;
  state_.nv = m.nv;
  state_.nj = model::RobotModel::kNj;
}

WholeBodyController::PatternWork& WholeBodyController::patternWork(unsigned mask) {
  const std::size_t n = std::size_t{1} << contacts_.size();
  if (work_.size() < n) work_.resize(n);  // contacts are added at setup; allocation only then
  auto& w = work_[mask];
  if (!w) {
    w = std::make_unique<PatternWork>();
    w->solver = std::make_unique<LexicographicSolver>(factory_, lex_);
  }
  return *w;
}

void WholeBodyController::prewarm(const Eigen::VectorXd& q, const Eigen::VectorXd& v) {
  const std::vector<Contact> saved_contacts = contacts_;
  std::vector<char> saved_active(tasks_.size());
  for (std::size_t k = 0; k < tasks_.size(); ++k) saved_active[k] = tasks_[k]->active;
  int nz_max = robot_.model().nv + model::RobotModel::kNj;
  for (const Contact& c : contacts_) nz_max += c.spec.type == ContactSpec::Type::Surface6D ? 6 : 3;
  for (auto& tk : tasks_) tk->reserve(nz_max);  // tasks first activated later (swing, unload) must not allocate then
  const unsigned n = 1u << contacts_.size();
  for (unsigned mask = 0; mask < n; ++mask) {
    for (std::size_t i = 0; i < contacts_.size(); ++i) {
      contacts_[i].active = (mask >> i) & 1u;
      contacts_[i].capture_anchor = contacts_[i].active;
    }
    solve(q, v, 0.0);
    patternWork(mask).solver->prewarmClassification();
  }
  contacts_ = saved_contacts;
  for (std::size_t k = 0; k < tasks_.size(); ++k) tasks_[k]->active = saved_active[k] != 0;
}

void WholeBodyController::injectSolverFailures(int n) {
  unsigned mask = 0;
  for (std::size_t i = 0; i < contacts_.size(); ++i)
    if (contacts_[i].active) mask |= 1u << i;
  patternWork(mask).solver->injectFailures(n);
}

int WholeBodyController::addContact(const ContactSpec& spec) {
  const auto& m = robot_.model();
  if (!m.existFrame(spec.frame)) throw std::invalid_argument("WBC contact " + spec.name + ": unknown frame " + spec.frame);
  Contact c;
  c.spec = spec;
  c.frame = m.getFrameId(spec.frame);
  const double mu_p = spec.mu / std::sqrt(2.0);
  if (spec.type == ContactSpec::Type::Surface6D) c.cone = contact::rectangleWrenchCone(mu_p, spec.half_x, spec.half_y);
  else c.cone = contact::pointFrictionPyramid(mu_p);
  contacts_.push_back(c);
  J_.emplace_back(6, m.nv);
  rhs_.emplace_back();
  return static_cast<int>(contacts_.size()) - 1;
}

void WholeBodyController::setContactActive(int i, bool active) {
  Contact& c = contacts_.at(static_cast<std::size_t>(i));
  if (active && !c.active) c.capture_anchor = true;
  c.active = active;
}

void WholeBodyController::setContactActive(int i, bool active, const pinocchio::SE3& anchor) {
  Contact& c = contacts_.at(static_cast<std::size_t>(i));
  c.active = active;
  c.capture_anchor = false;
  c.anchor = anchor;
}

Task& WholeBodyController::addTask(std::unique_ptr<Task> task) {
  for (const auto& t : tasks_)
    if (t->name() == task->name()) throw std::invalid_argument("WBC: duplicate task name " + task->name());
  tasks_.push_back(std::move(task));
  return *tasks_.back();
}

Task& WholeBodyController::task(const std::string& name) {
  for (auto& t : tasks_)
    if (t->name() == name) return *t;
  throw std::invalid_argument("WBC: no task " + name);
}

// All model terms for this tick (Pinocchio; spatial quantities [lin; ang], frames LOCAL_WORLD_ALIGNED).
void WholeBodyController::computeTerms(pinocchio::Data& data, const Eigen::VectorXd& q, const Eigen::VectorXd& v) {
  const auto& m = robot_.model();
  if (zero_nv_.size() != m.nv) zero_nv_.setZero(m.nv);  // drift accelerations (a = 0); member: no per-tick allocation
  const Eigen::VectorXd& zero = zero_nv_;
  pinocchio::crba(m, data, q);  // includes model.armature (D-025)
  M_ = data.M;
  M_.triangularView<Eigen::StrictlyLower>() = M_.transpose().triangularView<Eigen::StrictlyLower>();
  pinocchio::nonLinearEffects(m, data, q, v);
  // computeCentroidalMapTimeVariation reads data.vcom[0] without computing it (Pinocchio 4.1.0): without this call dAg used
  // the CoM velocity of the previous solve (D-058).
  pinocchio::centerOfMass(m, data, q, v, false);
  pinocchio::computeCentroidalMapTimeVariation(m, data, q, v);
  pinocchio::jacobianCenterOfMass(m, data, q, false);
  pinocchio::computeJointJacobians(m, data, q);
  pinocchio::forwardKinematics(m, data, q, v, zero);  // data.a = drift accelerations (a = 0)
  pinocchio::updateFramePlacements(m, data);
  pinocchio::centerOfMass(m, data, q, v, zero, false);  // com, vcom, acom (drift)
}

unsigned WholeBodyController::poseTerm(const std::string& n) const {
  auto ends = [&n](const char* s) { const std::string t(s); return n.size() >= t.size() && n.compare(n.size() - t.size(), t.size(), t) == 0; };
  if (n == "com") return kPoseCom;
  if (n == "base_orientation") return kPoseBase;
  if (n == "angular_momentum") return kPoseMomentum;
  if (ends("_sole_position") || ends("_sole_orientation")) return kPoseSwing;
  if (ends("_wrench")) return kPoseWrench;
  return 0u;  // joint-space and torque tasks: no base pose
}

const WbcOutput& WholeBodyController::solve(const Eigen::VectorXd& q, const Eigen::VectorXd& v, double t) {
  const auto t0 = std::chrono::steady_clock::now();
  const auto& m = robot_.model();
  const int nv = m.nv, nj = model::RobotModel::kNj;
  const double mg = robot_.mass() * kGravity;
  WbcOutput& out = out_;
  // Reset in place (a fresh WbcOutput would release every buffer's capacity each tick).
  out.ok = out.degraded = false;
  out.status = LexStatus::Ok;
  out.reason = "";
  out.dynamics_residual = out.contact_residual = out.cone_violation = out.torque_violation = out.viability_violation = 0.0;
  out.finite = true;
  out.viability_conflicts = 0;
  out.viability_conflict_joint = -1;
  out.infeasible_group = nullptr;
  out.infeasible_index = -1;
  out.level_residual.clear();
  // D-058 diagnostics: the model terms at the alternate base pose first (M_ is the same for both: it does not depend on it).
  const unsigned alt = diag_q != nullptr ? diag_terms : 0u;
  Eigen::Matrix3d Qab = Eigen::Matrix3d::Identity();  // alternate world axes -> this solve's world axes
  if (alt != 0u) {
    if (!diag_data_) diag_data_ = std::make_unique<pinocchio::Data>(m);
    computeTerms(*diag_data_, *diag_q, v);
  }
  computeTerms(data_, q, v);
  nle_ = (alt & kPoseGravity) ? &diag_data_->nle : &data_.nle;
  if (alt != 0u) Qab = data_.oMi[1].rotation() * diag_data_->oMi[1].rotation().transpose();  // joint 1: the free flyer

  // ---- layout ------------------------------------------------------------------------------------------
  WbcState& st = state_;
  st.q = q;
  st.v = v;
  st.t = t;
  st.contact_offset.assign(contacts_.size(), -1);
  st.contact_dim.assign(contacts_.size(), 0);
  int nz = nv, ncone = 0, ncrow = 0;
  for (std::size_t i = 0; i < contacts_.size(); ++i) {
    Contact& c = contacts_[i];
    st.contact_dim[i] = c.spec.type == ContactSpec::Type::Surface6D ? 6 : 3;
    if (!c.active) continue;
    if (c.capture_anchor) {
      c.anchor = data_.oMf[c.frame];
      c.capture_anchor = false;
    }
    st.contact_offset[i] = nz;
    nz += st.contact_dim[i];
    ncone += static_cast<int>(c.cone.rows());
    ncrow += st.contact_dim[i];
  }
  st.tau_offset = nz;
  nz += nj;
  st.nz = nz;
  st.nz_max = nv + nj;
  unsigned mask = 0;
  for (std::size_t i = 0; i < contacts_.size(); ++i) {
    st.nz_max += st.contact_dim[i];
    if (contacts_[i].active) mask |= 1u << i;
  }
  PatternWork& W = patternWork(mask);  // this contact pattern's workspaces (sizes fixed: no re-allocation)
  last_ = &W;

  // ---- scaling D (z = D z~): forces by m g, moments by m g x 0.1 m, torques by their limits ---------------
  W.D.setOnes(nz);
  for (std::size_t i = 0; i < contacts_.size(); ++i) {
    const int o = st.contact_offset[i];
    if (o < 0) continue;
    W.D.segment(o, 3).setConstant(mg);
    if (st.contact_dim[i] == 6) W.D.segment(o + 3, 3).setConstant(0.1 * mg);
  }
  const Eigen::VectorXd& effort = robot_.limits().effort;
  W.D.tail(nj) = effort;

  // ---- hard equalities: dynamics and stabilized contact acceleration ------------------------------------
  W.E.setZero(nv + ncrow, nz);
  W.e.resize(nv + ncrow);
  W.E.topLeftCorner(nv, nv) = M_;
  W.E.block(6, st.tau_offset, nj, nj) = -Eigen::MatrixXd::Identity(nj, nj);  // - S^T tau
  W.e.head(nv) = -*nle_;
  int row = nv;
  for (std::size_t i = 0; i < contacts_.size(); ++i) {
    const int o = st.contact_offset[i];
    if (o < 0) continue;
    Contact& c = contacts_[i];
    const int dim = st.contact_dim[i];
    J_[i].setZero();
    pinocchio::getFrameJacobian(m, data_, c.frame, pinocchio::LOCAL_WORLD_ALIGNED, J_[i]);
    const pinocchio::Motion drift = pinocchio::getFrameClassicalAcceleration(m, data_, c.frame, pinocchio::LOCAL_WORLD_ALIGNED);
    const pinocchio::SE3& X = data_.oMf[c.frame];
    Eigen::Matrix<double, 6, 1> target;
    target.head<3>() = -drift.linear() - s_.contact_kd * (J_[i].topRows<3>() * v) + s_.contact_kp * (c.anchor.translation() - X.translation());
    target.tail<3>() = -drift.angular() - s_.contact_kd * (J_[i].bottomRows<3>() * v) +
                       s_.contact_kp * pinocchio::log3(Eigen::Matrix3d(c.anchor.rotation() * X.rotation().transpose()));
    if (alt & (kPoseContactPos | kPoseContactOri)) {  // D-058: the anchor feedback as seen from the alternate base pose
      const pinocchio::SE3& Xa = diag_data_->oMf[c.frame];
      if (alt & kPoseContactPos)
        target.head<3>() += s_.contact_kp * (Qab * (c.anchor.translation() - Xa.translation()) - (c.anchor.translation() - X.translation()));
      if (alt & kPoseContactOri)
        target.tail<3>() += s_.contact_kp * (Qab * pinocchio::log3(Eigen::Matrix3d(c.anchor.rotation() * Xa.rotation().transpose())) -
                                             pinocchio::log3(Eigen::Matrix3d(c.anchor.rotation() * X.rotation().transpose())));
    }
    rhs_[i] = target;
    W.E.block(0, o, nv, dim) = -J_[i].topRows(dim).transpose();  // - J_i^T lambda_i
    W.E.block(row, 0, dim, nv) = J_[i].topRows(dim);
    W.e.segment(row, dim) = target.head(dim);
    row += dim;
  }

  // ---- hard inequalities: cones, torque limits, joint viability ------------------------------------------
  const int nc = ncone + 2 * 0 + nj + nj;
  W.C.setZero(nc, nz);
  W.l.setConstant(nc, -qp::kInf);
  W.u.setConstant(nc, qp::kInf);
  row = 0;
  for (std::size_t i = 0; i < contacts_.size(); ++i) {
    const int o = st.contact_offset[i];
    if (o < 0) continue;
    const Contact& c = contacts_[i];
    const Eigen::Matrix3d RT = data_.oMf[c.frame].rotation().transpose();  // world -> contact axes
    const int rows = static_cast<int>(c.cone.rows());
    if (st.contact_dim[i] == 6) {
      W.C.block(row, o, rows, 3).noalias() = c.cone.leftCols(3) * RT;  // noalias: no product temporary
      W.C.block(row, o + 3, rows, 3).noalias() = c.cone.rightCols(3) * RT;
    } else {
      W.C.block(row, o, rows, 3).noalias() = c.cone * RT;
    }
    W.u.segment(row, rows).setZero();
    row += rows;
  }
  for (int j = 0; j < nj; ++j, ++row) {  // |tau_j| <= effort_j
    W.C(row, st.tau_offset + j) = 1.0;
    W.l(row) = -effort(j);
    W.u(row) = effort(j);
  }
  const auto& L = robot_.limits();
  W.viability_row = row;
  for (int j = 0; j < nj; ++j, ++row) {  // joint viability on a_j (MATHEMATICS §11, simplified Del Prete)
    const double qj = q(7 + j), vj = v(6 + j), dt = s_.period, h = s_.viability_horizon, amax = s_.max_joint_acceleration;
    double lo = std::max((-L.v_max(j) - vj) / dt, -amax), hi = std::min((L.v_max(j) - vj) / dt, amax);
    bool conflict = false;
    if (lo > hi) {  // |v| beyond v_max by more than amax dt: brake at full capability
      lo = hi = vj > 0.0 ? -amax : amax;
      conflict = true;
    }
    const double plo = 2.0 * (L.q_min(j) - qj - vj * h) / (h * h), phi = 2.0 * (L.q_max(j) - qj - vj * h) / (h * h);
    const double nlo = std::max(lo, plo), nhi = std::min(hi, phi);
    if (!conflict && nlo <= nhi) {
      lo = nlo;
      hi = nhi;
    } else if (!conflict) {
      // Outside the viable set: no acceleration within the velocity/capability bounds stops the joint before
      // the limit within the horizon. The velocity and capability bounds stay hard; the joint may not
      // accelerate toward the violated limit (every such acceleration increases the overshoot); any braking
      // acceleration is allowed. How hard to brake and how to return is the joint-limit recovery TASK (soft, D-051):
      // a hard brake-to-rest row could make the whole problem infeasible. Reported (WbcOutput::viability_conflicts
      // -> safety supervisor).
      conflict = true;
      if (phi < lo) hi = std::max(lo, std::min(hi, 0.0));       // upper limit: a <= 0
      else if (plo > hi) lo = std::min(hi, std::max(lo, 0.0));  // lower limit: a >= 0
    }
    if (conflict) {
      if (out.viability_conflicts == 0) out.viability_conflict_joint = j;
      ++out.viability_conflicts;
    }
    W.C(row, 6 + j) = 1.0;
    W.l(row) = lo;
    W.u(row) = hi;
  }

  // ---- task levels -----------------------------------------------------------------------------------------
  // Group the active tasks by level (ascending), in member storage (no allocation after warm-up).
  // Every task keeps its rows; an inactive one contributes zero rows (D-045: the level sizes, and with them every
  // workspace of this contact pattern, do not change when tasks are switched on or off).
  level_ids_.clear();
  if (alt != 0u) {  // D-058: the same layout, the alternate model data
    diag_state_ = st;
    diag_state_.data = diag_data_.get();
    diag_state_.q = *diag_q;
  }
  for (auto& tk : tasks_) {
    const unsigned pt = alt != 0u ? poseTerm(tk->name()) : 0u;
    if (tk->active) tk->update((alt & pt & ~static_cast<unsigned>(kPoseWrench)) ? diag_state_ : st);
    if (tk->active && (alt & pt & kPoseWrench)) {  // the reference (alternate world axes) rotated into this world
      tk->b.head<3>() = (Qab * tk->b.head<3>()).eval();
      tk->b.segment<3>(3) = (Qab * tk->b.segment<3>(3)).eval();
    }
    const int lvl = s_.mode == WbcMode::Weighted ? 1 : tk->level;
    if (std::find(level_ids_.begin(), level_ids_.end(), lvl) == level_ids_.end()) level_ids_.push_back(lvl);
  }
  std::sort(level_ids_.begin(), level_ids_.end());
  if (level_tasks_.size() < level_ids_.size()) level_tasks_.resize(level_ids_.size());
  for (auto& lt : level_tasks_) lt.clear();
  for (auto& tk : tasks_) {
    const int lvl = s_.mode == WbcMode::Weighted ? 1 : tk->level;
    const auto it = std::find(level_ids_.begin(), level_ids_.end(), lvl);
    level_tasks_[static_cast<std::size_t>(it - level_ids_.begin())].push_back(tk.get());
  }
  W.levels.resize(level_ids_.size());
  for (std::size_t li = 0; li < level_ids_.size(); ++li) {
    const std::vector<Task*>& tlist = level_tasks_[li];
    int rows = 0;
    for (Task* tk : tlist) rows += tk->dim();
    WeightedRows& lv = W.levels[li];
    lv.B.setZero(rows, nz);
    lv.r.setZero(rows);
    int r = 0;
    for (Task* tk : tlist) {
      if (!tk->active) {  // zero rows (B, r already zeroed)
        r += tk->dim();
        continue;
      }
      for (int k = 0; k < tk->dim(); ++k, ++r) {
        const double sw = std::sqrt(std::max(0.0, tk->weight(k)));
        lv.B.row(r) = sw * tk->A.row(k).head(nz).cwiseProduct(W.D.transpose());
        lv.r(r) = sw * tk->b(k);
      }
    }
  }
  // Scaled hard constraints.
  W.Es.noalias() = W.E * W.D.asDiagonal();
  W.Cs.noalias() = W.C * W.D.asDiagonal();
  out.setup_us = usSince(t0);

  // ---- solve ---------------------------------------------------------------------------------------------
  const auto t1 = std::chrono::steady_clock::now();
  const Eigen::VectorXd* centre = nullptr;
  if (s_.continuity && have_prev_) {  // D-054: the previous certified solution in this pattern's (scaled) layout
    W.centre.resize(nz);
    W.centre.head(nv) = prev_a_;
    for (std::size_t i = 0; i < contacts_.size(); ++i) {
      const int o = st.contact_offset[i];
      if (o >= 0) W.centre.segment(o, st.contact_dim[i]) = prev_w_[i].head(st.contact_dim[i]);
    }
    W.centre.tail(nj) = prev_tau_;
    W.centre.array() /= W.D.array();
    centre = &W.centre;
  }
  out.lex = W.solver->solve(W.Es, W.e, W.Cs, W.l, W.u, W.levels, W.zs, centre);  // copy into persistent storage (no allocation once sized)
  out.infeasible_group = nullptr;
  out.infeasible_index = -1;
  if (out.lex.worst_row >= 0) {  // row layout of W.C above: cones (active contacts in order), torque, viability
    int r = out.lex.worst_row;
    for (std::size_t i = 0; i < contacts_.size() && out.infeasible_group == nullptr; ++i) {
      if (st.contact_offset[i] < 0) continue;
      const int rows = static_cast<int>(contacts_[i].cone.rows());
      if (r < rows) {
        out.infeasible_group = "cone";
        out.infeasible_index = static_cast<int>(i);
      } else {
        r -= rows;
      }
    }
    if (out.infeasible_group == nullptr) {
      out.infeasible_group = r < nj ? "torque" : "viability";
      out.infeasible_index = r < nj ? r : r - nj;
    }
  }
  out.solve_us = usSince(t1);
  out.status = out.lex.status;
  W.z = W.D.cwiseProduct(W.zs);
  out.a = W.z.head(nv);
  out.tau = W.z.tail(nj);
  out.wrench.assign(contacts_.size(), Eigen::Matrix<double, 6, 1>::Zero());
  for (std::size_t i = 0; i < contacts_.size(); ++i) {
    const int o = st.contact_offset[i];
    if (o >= 0) out.wrench[i].head(st.contact_dim[i]) = W.z.segment(o, st.contact_dim[i]);
  }
  for (const auto& lv : W.levels) {
    W.lres.noalias() = lv.B * W.zs;
    W.lres -= lv.r;
    out.level_residual.push_back(W.lres.norm());
  }
  // Regularization bias removed by the refinement, per task in physical units (rows of B are sqrt(w) A D,
  // so a row's shift divided by sqrt(w) is the change of A z).
  for (std::size_t li = 0; li < level_ids_.size(); ++li) {
    const Eigen::VectorXd& shift = W.solver->levelShift(li);
    int r = 0;
    for (Task* tk : level_tasks_[li]) {
      double s2 = 0.0;
      for (int k = 0; k < tk->dim(); ++k, ++r) {
        const double w = tk->weight(k);
        if (w > 0.0 && r < shift.size()) s2 += shift(r) * shift(r) / w;
      }
      tk->refine_shift = std::sqrt(s2);
    }
  }
  verify(out, W);
  if (out.ok && s_.continuity) {  // D-054: remember the certified solution (pattern-independent layout; sized once)
    prev_a_ = out.a;
    prev_tau_ = out.tau;
    prev_w_.resize(contacts_.size());
    for (std::size_t i = 0; i < contacts_.size(); ++i) prev_w_[i] = out.wrench[i];
    have_prev_ = true;
  }
  out.total_us = usSince(t0);
  return out;
}

const WbcOutput& WholeBodyController::refuse(const char* reason) {
  out_.ok = out_.degraded = false;
  out_.reason = reason;
  out_.viability_conflicts = 0;
  out_.viability_conflict_joint = -1;
  out_.infeasible_group = nullptr;
  out_.infeasible_index = -1;
  out_.setup_us = out_.solve_us = out_.total_us = 0.0;
  return out_;
}

// Independent verification in physical units (not the solver's report).
void WholeBodyController::verify(WbcOutput& out, const PatternWork& W) {
  const auto& m = robot_.model();
  const int nv = m.nv, nj = model::RobotModel::kNj;
  const double mg = robot_.mass() * kGravity;
  const WbcState& st = state_;
  Eigen::VectorXd& dyn = dyn_;
  dyn.noalias() = M_ * out.a;
  dyn += *nle_;
  dyn.tail(nj) -= out.tau;
  double contact = 0.0, cone = 0.0;
  for (std::size_t i = 0; i < contacts_.size(); ++i) {
    const int o = st.contact_offset[i];
    if (o < 0) continue;
    const int dim = st.contact_dim[i];
    dyn.noalias() -= J_[i].topRows(dim).transpose() * out.wrench[i].head(dim);
    cres_.noalias() = J_[i].topRows(dim) * out.a;
    cres_ -= rhs_[i].head(dim);
    // (Eigen's max-reductions do not reliably propagate NaN: non-finite residuals are flagged explicitly.)
    const double ci = cres_.allFinite() ? cres_.lpNorm<Eigen::Infinity>() / std::max(1.0, rhs_[i].head(dim).lpNorm<Eigen::Infinity>())
                                        : std::numeric_limits<double>::quiet_NaN();
    contact = std::isnan(ci) || std::isnan(contact) ? std::numeric_limits<double>::quiet_NaN() : std::max(contact, ci);
    const Eigen::Matrix3d RT = data_.oMf[contacts_[i].frame].rotation().transpose();
    Eigen::Matrix<double, 6, 1> wl = Eigen::Matrix<double, 6, 1>::Zero();
    wl.head<3>() = RT * out.wrench[i].head<3>();
    if (dim == 6) wl.tail<3>() = RT * out.wrench[i].tail<3>();
    cone_buf_.noalias() = contacts_[i].cone * wl.head(dim);
    const double vi = cone_buf_.allFinite() ? cone_buf_.maxCoeff() / mg : std::numeric_limits<double>::quiet_NaN();
    cone = std::isnan(vi) || std::isnan(cone) ? std::numeric_limits<double>::quiet_NaN() : std::max(cone, vi);
  }
  out.dynamics_residual = dyn.allFinite() ? dyn.lpNorm<Eigen::Infinity>() / std::max(1.0, nle_->lpNorm<Eigen::Infinity>())
                                          : std::numeric_limits<double>::quiet_NaN();
  out.contact_residual = contact;
  out.cone_violation = cone;  // may be negative (strictly inside); NaN propagates (no std::max(0, NaN) = 0)
  out.torque_violation = out.tau.allFinite()
                             ? ((out.tau.cwiseAbs() - robot_.limits().effort).cwiseQuotient(robot_.limits().effort)).maxCoeff()
                             : std::numeric_limits<double>::quiet_NaN();
  double viab = 0.0;
  for (int j = 0; j < nj; ++j) {
    const double a = out.a(6 + j), lo = W.l(W.viability_row + j), hi = W.u(W.viability_row + j);
    const double vj = std::max(lo - a, a - hi) / std::max({1.0, std::abs(lo), std::abs(hi)});
    viab = std::isnan(vj) ? vj : std::max(viab, vj);
  }
  out.viability_violation = viab;
  out.finite = out.a.allFinite() && out.tau.allFinite();
  for (std::size_t i = 0; i < contacts_.size(); ++i) out.finite = out.finite && out.wrench[i].allFinite();
  const bool solved = out.status == LexStatus::Ok || out.status == LexStatus::LaterLevelQpFailure;
  out.degraded = out.status == LexStatus::LaterLevelQpFailure;
  // NaN-safe: every test is "not within tolerance", so a NaN residual fails it.
  if (!solved) out.reason = toString(out.status);
  else if (!out.finite) out.reason = "non-finite output";
  else if (!(out.dynamics_residual <= s_.tol_dynamics)) out.reason = "dynamics residual";
  else if (!(out.contact_residual <= s_.tol_contact)) out.reason = "contact residual";
  else if (!(out.cone_violation <= s_.tol_cone)) out.reason = "cone violation";
  else if (!(out.torque_violation <= s_.tol_torque)) out.reason = "torque limit";
  else if (!(out.viability_violation <= s_.tol_viability)) out.reason = "joint viability";
  out.cone_violation = std::max(0.0, out.cone_violation);  // reported as a violation (>= 0) once checked
  out.torque_violation = std::max(0.0, out.torque_violation);
  out.ok = solved && out.reason[0] == '\0';
  (void)nv;
}

}  // namespace hc::wbc
