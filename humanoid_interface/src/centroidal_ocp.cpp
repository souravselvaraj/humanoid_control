#include "humanoid_interface/centroidal_ocp.hpp"

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/centroidal-derivatives.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/frames-derivatives.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics-derivatives.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/spatial.hpp>

#include <Eigen/LU>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace hc::mpc {

using Eigen::Matrix3d;
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using model::Side;

namespace {

constexpr int kNv = 29, kNq = 30;
constexpr double kGravity = 9.81;

Matrix3d skew(const Vector3d& a) {
  Matrix3d S;
  S << 0, -a.z(), a.y(), a.z(), 0, -a.x(), -a.y(), a.x(), 0;
  return S;
}

}  // namespace

struct CentroidalOcp::Work {
  explicit Work(const pinocchio::Model& m) : data(m) {
    v = VectorXd::Zero(kNv);
    a0 = VectorXd::Zero(kNv);
    dv = VectorXd::Zero(kNv);
    dq = VectorXd::Zero(kNv);
    Aj = MatrixXd::Zero(6, kNj);
    dv_dh = MatrixXd::Zero(kNv, 6);
    dv_dq = MatrixXd::Zero(kNv, kNv);
    dv_dvj = MatrixXd::Zero(kNv, kNj);
    D0 = MatrixXd::Zero(kNv, kNv);
    D1 = MatrixXd::Zero(kNv, kNv);
    Jd = MatrixXd::Zero(kNv, kNv);
    dh_dq = MatrixXd::Zero(6, kNv);
    dhdot_dq = dhdot_dv = dhdot_da = dh_dq;
    Jcom = MatrixXd::Zero(3, kNv);
    for (int i = 0; i < 2; ++i) {
      Jl[i] = MatrixXd::Zero(6, kNv);
      Jw[i] = Jl[i];
      dvq_l[i] = Jl[i];
      dvv_l[i] = Jl[i];
      de_dq[i] = Jl[i];
    }
    tmp6 = MatrixXd::Zero(6, kNv);
    // Intermediates of the derivative evaluation, preallocated (D-053: no heap allocation per stage evaluation; they hold
    // exactly the temporaries Eigen formed before, so the arithmetic is unchanged).
    solve_vj = MatrixXd::Zero(6, kNj);
    solve_q = MatrixXd::Zero(6, kNv);
    jdiff = MatrixXd::Zero(3, kNv);
    row = Eigen::RowVectorXd::Zero(kNv);
    wdq = VectorXd::Zero(kNv);
    qv = VectorXd::Zero(kNq);
    grow = Eigen::RowVectorXd::Zero(kNv);
    jz = Eigen::RowVectorXd::Zero(kNv);
    JdW = MatrixXd::Zero(kNv, kNv);
  }
  pinocchio::Data data;
  Eigen::PartialPivLU<Eigen::Matrix<double, 6, 6>> lu;
  Eigen::Matrix<double, 6, 6> Ab;
  VectorXd v, a0, dv, dq;
  MatrixXd Aj, dv_dh, dv_dq, dv_dvj, D0, D1, Jd, dh_dq, dhdot_dq, dhdot_dv, dhdot_da, Jcom, tmp6;
  MatrixXd Jl[2], Jw[2], dvq_l[2], dvv_l[2], de_dq[2];
  MatrixXd solve_vj, solve_q, jdiff, JdW;
  Eigen::RowVectorXd row, grow, jz;
  VectorXd wdq, qv;  // qv: the configuration as a plain vector for Pinocchio's derivative algorithms
  std::unique_ptr<CentroidalStep> step;  // D-066: null for the Euler step
};

CentroidalOcp::CentroidalOcp(const model::RobotModel& robot, CentroidalSettings settings)
    : robot_(robot), s_(settings), mass_(robot.mass()), mg_(robot.mass() * kGravity),
      cone_(contact::rectangleWrenchCone(settings.mu / std::sqrt(2.0), settings.sole_half_x, settings.sole_half_y)) {
  if (s_.N < 1 || s_.dt <= 0.0) throw std::invalid_argument("CentroidalOcp: N >= 1 and dt > 0 required");
  const auto& L = robot.limits();
  for (int k = 0; k <= s_.N; ++k) {
    ocp::NlpStageStructure st;
    st.nxq = kNxq;
    st.ndx = kNx;
    st.nu = k < s_.N ? kNu : 0;
    if (k < s_.N)
      for (int i = 0; i < kNu; ++i) st.idxbu.push_back(i);
    if (k > 0)
      for (int j = 0; j < kNj; ++j) st.idxbx.push_back(12 + j);
    st.ng = k < s_.N ? kNg : 0;
    structure_.push_back(st);
    work_.push_back(std::make_unique<Work>(robot.model()));
    if (s_.integrator != Integrator::Euler && k < s_.N) work_.back()->step = std::make_unique<CentroidalStep>(robot, s_.dt);
  }
  (void)L;
  stance_.assign(static_cast<std::size_t>(s_.N + 1), {true, true});
  foothold_.assign(static_cast<std::size_t>(s_.N + 1), {pinocchio::SE3::Identity(), pinocchio::SE3::Identity()});
  swing_ = foothold_;
  swing_vel_.assign(static_cast<std::size_t>(s_.N + 1), {Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()});
  swing_dz_.assign(static_cast<std::size_t>(s_.N + 1), {0.0, 0.0});
  fz_max_.assign(static_cast<std::size_t>(s_.N + 1), {std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()});
  swing_relative_.assign(static_cast<std::size_t>(s_.N + 1), {true, true});
  x_ref_.assign(static_cast<std::size_t>(s_.N + 1), VectorXd::Zero(kNxq));
  u_ref_.assign(static_cast<std::size_t>(s_.N + 1), VectorXd::Zero(kNu));
  wx_ = VectorXd::Zero(kNx);
  wx_.segment<3>(0).setConstant(1.0 / s_.sigma_hlin);
  wx_.segment<3>(3).setConstant(1.0 / s_.sigma_hang);
  wx_.segment<3>(6).setConstant(s_.track_com ? 0.0 : 1.0 / s_.sigma_pos);
  c_ref_.assign(static_cast<std::size_t>(s_.N + 1), Eigen::Vector3d::Zero());
  wx_.segment<3>(9).setConstant(1.0 / s_.sigma_ori);
  if (s_.sigma_joint_each.size() == kNj) wx_.tail(kNj) = s_.sigma_joint_each.cwiseInverse();
  else wx_.tail(kNj).setConstant(1.0 / s_.sigma_joint);
  wu_ = VectorXd::Zero(kNu);
  for (int i = 0; i < 2; ++i) {
    wu_.segment<3>(6 * i).setConstant(1.0 / s_.sigma_force);
    wu_.segment<3>(6 * i + 3).setConstant(1.0 / s_.sigma_torque);
  }
  wu_.tail(kNj).setConstant(1.0 / s_.sigma_jvel);
}

CentroidalOcp::~CentroidalOcp() = default;

void CentroidalOcp::setStance(int k, bool left, bool right) { stance_.at(static_cast<std::size_t>(k)) = {left, right}; }
bool CentroidalOcp::stance(int k, Side side) const { return stance_.at(static_cast<std::size_t>(k))[static_cast<int>(side)]; }
void CentroidalOcp::setAnchor(Side side, const pinocchio::SE3& pose) {
  for (auto& f : foothold_) f[static_cast<std::size_t>(side)] = pose;
}
void CentroidalOcp::setFoothold(int k, Side side, const pinocchio::SE3& pose) {
  foothold_.at(static_cast<std::size_t>(k))[static_cast<std::size_t>(side)] = pose;
}
void CentroidalOcp::setSwingTarget(int k, Side side, const pinocchio::SE3& pose, const Eigen::Vector3d& velocity) {
  const auto kk = static_cast<std::size_t>(k), i = static_cast<std::size_t>(side);
  swing_.at(kk)[i] = pose;
  swing_vel_.at(kk)[i] = velocity;
  swing_relative_.at(kk)[i] = false;
}
void CentroidalOcp::setSwingReference(int k, Side side, double z_ref, double zdot_ref) {
  const auto kk = static_cast<std::size_t>(k), i = static_cast<std::size_t>(side);
  swing_dz_.at(kk)[i] = z_ref;
  swing_vel_.at(kk)[i] = Eigen::Vector3d(0.0, 0.0, zdot_ref);
  swing_relative_.at(kk)[i] = true;
}
const pinocchio::SE3& CentroidalOcp::anchor(Side side) const { return foothold(0, side); }
const pinocchio::SE3& CentroidalOcp::foothold(int k, Side side) const {
  return foothold_.at(static_cast<std::size_t>(k))[static_cast<std::size_t>(side)];
}
pinocchio::SE3 CentroidalOcp::footTarget(int k, Side side) const {
  const auto kk = static_cast<std::size_t>(k), i = static_cast<std::size_t>(side);
  if (stance(k, side)) return foothold(k, side);
  if (!swing_relative_.at(kk)[i]) return swing_[kk][i];
  pinocchio::SE3 T = foothold(k, side);
  T.translation().z() += swing_dz_[kk][i];
  return T;
}
Eigen::Vector3d CentroidalOcp::swingVelocity(int k, Side side) const {
  return swing_vel_.at(static_cast<std::size_t>(k))[static_cast<std::size_t>(side)];
}
void CentroidalOcp::setStateReference(const VectorXd& x_ref) {
  for (auto& x : x_ref_) x = x_ref;
}
void CentroidalOcp::setStateReference(int k, const VectorXd& x_ref) { x_ref_.at(static_cast<std::size_t>(k)) = x_ref; }

CentroidalOcp::SoleState CentroidalOcp::soleState(const VectorXd& x, const VectorXd& u) const {
  pinocchio::Data d(robot_.model());
  return soleState(d, x, u);
}

CentroidalOcp::SoleState CentroidalOcp::soleState(pinocchio::Data& d, const VectorXd& x, const VectorXd& u) const {
  SoleStateWork w;
  return soleState(d, w, x, u);
}

CentroidalOcp::SoleState CentroidalOcp::soleState(pinocchio::Data& d, SoleStateWork& w, const VectorXd& x, const VectorXd& u) const {
  const pinocchio::Model& model = robot_.model();
  VectorXd& q = w.q;
  q = x.tail(kNq);
  pinocchio::computeCentroidalMap(model, d, q);
  pinocchio::updateFramePlacements(model, d);
  SoleState out;
  out.com = d.com[0];
  VectorXd& v = w.v;
  v.setZero(kNv);
  if (u.size() == kNu) {
    Eigen::Matrix<double, 6, 1> rhs = mass_ * x.head<6>();
    rhs.noalias() -= d.Ag.rightCols(kNj) * u.tail(kNj);
    v.head<6>() = Eigen::Matrix<double, 6, 6>(d.Ag.leftCols<6>()).partialPivLu().solve(rhs);
    v.tail(kNj) = u.tail(kNj);
  }
  pinocchio::computeJointJacobians(model, d, q);
  MatrixXd& J = w.J;
  J.setZero(6, kNv);
  for (int i = 0; i < 2; ++i) {
    const auto frame = robot_.soleFrame(static_cast<Side>(i));
    out.pose[i] = d.oMf[frame];
    J.setZero();  // getFrameJacobian writes only the columns of the frame's support chain
    pinocchio::getFrameJacobian(model, d, frame, pinocchio::LOCAL, J);
    out.velocity[i].noalias() = J * v;
  }
  return out;
}
void CentroidalOcp::setComReference(int k, const Vector3d& c_ref) { c_ref_.at(static_cast<std::size_t>(k)) = c_ref; }

void CentroidalOcp::setInputReference(const VectorXd& u_ref) {
  for (auto& u : u_ref_) u = u_ref;
}
void CentroidalOcp::setInputReference(int k, const VectorXd& u_ref) { u_ref_.at(static_cast<std::size_t>(k)) = u_ref; }

VectorXd CentroidalOcp::stateFromConfiguration(const VectorXd& q) {
  VectorXd x = VectorXd::Zero(kNxq);
  x.tail(kNq) = q;
  return x;
}

void CentroidalOcp::setNormalForceLimit(int k, Side side, double fz_max) {
  fz_max_.at(static_cast<std::size_t>(k))[static_cast<std::size_t>(side)] = fz_max;
}

VectorXd CentroidalOcp::referenceInput(const VectorXd& x, bool left, bool right, const Vector3d& com_acc, const Vector3d& zmp) const {
  pinocchio::Data data(robot_.model());
  VectorXd u;
  referenceInput(data, x, left, right, com_acc, zmp, u);
  return u;
}

void CentroidalOcp::referenceInput(pinocchio::Data& data, const VectorXd& x, bool left, bool right, const Vector3d& com_acc,
                                   const Vector3d& zmp, VectorXd& u) const {
  // Joint placements, then only the two sole frames (framesForwardKinematics computes every frame the same way).
  pinocchio::forwardKinematics(robot_.model(), data, x.tail(kNq));
  const Vector3d pl = pinocchio::updateFramePlacement(robot_.model(), data, robot_.soleFrame(Side::Left)).translation();
  const Vector3d pr = pinocchio::updateFramePlacement(robot_.model(), data, robot_.soleFrame(Side::Right)).translation();
  referenceInputAtSoles(pl, pr, left, right, com_acc, zmp, u);
}

void CentroidalOcp::referenceInputAtSoles(const Vector3d& pl, const Vector3d& pr, bool left, bool right, const Vector3d& com_acc,
                                          const Vector3d& zmp, VectorXd& u) const {
  const Vector3d F = mass_ * (com_acc + Vector3d(0.0, 0.0, 9.81));
  u.resize(kNu);
  u.setZero();
  if (left && right) {
    const Vector3d d = pl - pr;
    const double alpha = std::clamp((zmp - pr).head<2>().dot(d.head<2>()) / std::max(d.head<2>().squaredNorm(), 1e-9), 0.0, 1.0);
    const Vector3d fl = alpha * F, fr = (1.0 - alpha) * F;
    // Moment about the ZMP of the forces at the sole points; the residual is cancelled by the sole torques.
    const Vector3d moment = (pl - zmp).cross(fl) + (pr - zmp).cross(fr);
    u.segment<3>(0) = fl;
    u.segment<3>(3) = -0.5 * moment;
    u.segment<3>(6) = fr;
    u.segment<3>(9) = -0.5 * moment;
  } else if (left || right) {
    const Vector3d ps = left ? pl : pr;
    const int o = left ? 0 : 6;
    u.segment<3>(o) = F;
    u.segment<3>(o + 3) = (zmp - ps).cross(F);  // the force acts through the ZMP
  }
}

VectorXd CentroidalOcp::referenceInput(const VectorXd& x, bool left, bool right) const {
  pinocchio::Data data(robot_.model());
  VectorXd u;
  referenceInput(data, x, left, right, u);
  return u;
}

void CentroidalOcp::referenceInput(pinocchio::Data& data, const VectorXd& x, bool left, bool right, VectorXd& u) const {
  const auto q = x.tail(kNq);
  pinocchio::forwardKinematics(robot_.model(), data, q);
  const Vector3d pl = pinocchio::updateFramePlacement(robot_.model(), data, robot_.soleFrame(Side::Left)).translation();
  const Vector3d pr = pinocchio::updateFramePlacement(robot_.model(), data, robot_.soleFrame(Side::Right)).translation();
  const Vector3d c = pinocchio::centerOfMass(robot_.model(), data, q);
  u.resize(kNu);
  u.setZero();
  if (left && right) {
    // Lever rule along y for the vertical forces; residual moment about the CoM shared as sole torques.
    const double alpha = (c.y() - pr.y()) / (pl.y() - pr.y());
    const Vector3d fl(0, 0, alpha * mg_), fr(0, 0, (1.0 - alpha) * mg_);
    const Vector3d moment = (pl - c).cross(fl) + (pr - c).cross(fr);
    u.segment<3>(0) = fl;
    u.segment<3>(3) = -0.5 * moment;
    u.segment<3>(6) = fr;
    u.segment<3>(9) = -0.5 * moment;
  } else if (left || right) {
    const Vector3d ps = left ? pl : pr, f(0, 0, mg_);
    const int o = left ? 0 : 6;
    u.segment<3>(o) = f;
    u.segment<3>(o + 3) = -(ps - c).cross(f);
  }
}

// Outputs are resized to their fixed sizes (no reallocation when already sized, as in the solvers).
void CentroidalOcp::integrate(int, const VectorXd& x, const VectorXd& dx, VectorXd& out) const {
  out.resize(kNxq);
  out.head<6>() = x.head<6>() + dx.head<6>();
  pinocchio::integrate(robot_.model(), x.tail(kNq), dx.tail(kNv), out.tail(kNq));
}

void CentroidalOcp::difference(int, const VectorXd& x0, const VectorXd& x1, VectorXd& dx) const {
  dx.resize(kNx);
  dx.head<6>() = x1.head<6>() - x0.head<6>();
  pinocchio::difference(robot_.model(), x0.tail(kNq), x1.tail(kNq), dx.tail(kNv));
}

void CentroidalOcp::differenceJacobian(int k, const VectorXd& x0, const VectorXd& x1, MatrixXd& J) const {
  Work& w = *work_[static_cast<std::size_t>(k)];
  J.resize(kNx, kNx);
  J.setZero();
  J.topLeftCorner<6, 6>().setIdentity();
  pinocchio::dDifference(robot_.model(), x0.tail(kNq), x1.tail(kNq), w.Jd, pinocchio::ARG1);
  J.bottomRightCorner(kNv, kNv) = w.Jd;
}

void CentroidalOcp::evaluate(int k, const VectorXd& x, const VectorXd& u, bool derivatives, ocp::StageEvaluation& e) const {
  const auto ks = static_cast<std::size_t>(k);
  Work& w = *work_[ks];
  const pinocchio::Model& model = robot_.model();
  pinocchio::Data& d = w.data;
  const bool terminal = k == s_.N;
  const auto hb = x.head<6>();
  const auto q = x.tail(kNq);

  // ---- kinematics, centroidal map, CoM, sole poses --------------------------------------------------
  pinocchio::computeCentroidalMap(model, d, q);
  pinocchio::updateFramePlacements(model, d);
  const Vector3d c = d.com[0];
  Vector3d p[2];
  Matrix3d R[2];
  for (int i = 0; i < 2; ++i) {
    p[i] = d.oMf[robot_.soleFrame(static_cast<Side>(i))].translation();
    R[i] = d.oMf[robot_.soleFrame(static_cast<Side>(i))].rotation();
  }

  // ---- cost: 1/2 |Wx (x (-) x_ref)|^2 + 1/2 |Wu (u - u_ref)|^2 (Gauss-Newton) -------------------------
  const double tf = terminal ? s_.terminal_factor : 1.0;
  const VectorXd& x_ref = x_ref_[ks];
  pinocchio::difference(model, x_ref.tail(kNq), q, w.dq);
  double cost = 0.0;
  for (int i = 0; i < 6; ++i) cost += 0.5 * tf * std::pow(wx_(i) * (hb(i) - x_ref(i)), 2);
  for (int i = 0; i < kNv; ++i) cost += 0.5 * tf * std::pow(wx_(6 + i) * w.dq(i), 2);
  const VectorXd& u_ref = u_ref_[ks];
  if (!terminal)
    for (int i = 0; i < kNu; ++i) cost += 0.5 * std::pow(wu_(i) * (u(i) - u_ref(i)), 2);
  const Vector3d r_com = s_.track_com ? Vector3d(c - c_ref_[ks]) : Vector3d::Zero();
  const double wc2 = tf / (s_.sigma_pos * s_.sigma_pos);
  if (s_.track_com) cost += 0.5 * wc2 * r_com.squaredNorm();
  e.cost = cost;

  // ---- state bounds (joint positions, stages >= 1) ----------------------------------------------------
  if (k > 0) {
    e.xb = q.tail(kNj);
    e.lbx = robot_.limits().q_min;
    e.ubx = robot_.limits().q_max;
  }

  Vector3d e_pos[2], e_rot[2];  // sole pose errors w.r.t. the anchor (sole frame), stages k < N
  Vector3d r_swing[2];          // swing-foot position error in world axes, stages k < N
  if (!terminal) {
    // ---- velocity: A_b v_b = m hbar - A_j v_j (LU; no inverse) ---------------------------------------
    const auto vj = u.tail(kNj);
    w.Ab = d.Ag.leftCols<6>();
    w.Aj = d.Ag.rightCols(kNj);
    w.lu.compute(w.Ab);
    Eigen::Matrix<double, 6, 1> rhs = mass_ * hb;
    rhs.noalias() -= w.Aj * vj;
    w.v.head<6>() = w.lu.solve(rhs);
    w.v.tail(kNj) = vj;

    // ---- dynamics ----------------------------------------------------------------------------------
    const Vector3d f[2] = {u.segment<3>(0), u.segment<3>(6)};
    const Vector3d tau[2] = {u.segment<3>(3), u.segment<3>(9)};
    Vector3d hdot_lin(0, 0, -kGravity), hdot_ang = Vector3d::Zero();
    for (int i = 0; i < 2; ++i) {
      hdot_lin += f[i] / mass_;
      hdot_ang += ((p[i] - c).cross(f[i]) + tau[i]) / mass_;
    }
    e.f.head<3>() = hb.head<3>() + s_.dt * hdot_lin;
    e.f.segment<3>(3) = hb.tail<3>() + s_.dt * hdot_ang;
    w.dv = s_.dt * w.v;
    pinocchio::integrate(model, q, w.dv, e.f.tail(kNq));
    StageStart start;  // D-066: another integrator replaces e.f (and its Jacobians below)
    if (w.step) {
      start.com = c;
      start.sole[0] = p[0];
      start.sole[1] = p[1];
      start.R = d.oMi[1].rotation();  // joint 1: the free flyer
      start.v = &w.v;
      if (!derivatives) w.step->step(s_.integrator, start, x, u, e.f, false, nullptr, nullptr);
    }

    // ---- input bounds: swing wrench = 0; joint velocity limits ----------------------------------------
    const auto& st = stance_[ks];
    for (int i = 0; i < 2; ++i)
      for (int r = 0; r < 6; ++r) {
        const int row = 6 * i + r;
        e.lbu(row) = st[i] ? -1.0 : 0.0;
        e.ubu(row) = st[i] ? 1.0 : 0.0;
        e.mask_lbu(row) = e.mask_ubu(row) = st[i] ? 0.0 : 1.0;
      }
    for (int i = 0; i < 2; ++i)  // optional normal-force ceiling (lift-off ramp)
      if (st[i] && std::isfinite(fz_max_[ks][static_cast<std::size_t>(i)])) {
        e.ubu(6 * i + 2) = fz_max_[ks][static_cast<std::size_t>(i)];
        e.mask_ubu(6 * i + 2) = 1.0;
      }
    e.lbu.tail(kNj) = -robot_.limits().v_max;
    e.ubu.tail(kNj) = robot_.limits().v_max;
    e.mask_lbu.tail(kNj).setOnes();
    e.mask_ubu.tail(kNj).setOnes();

    // ---- general rows -----------------------------------------------------------------------------
    pinocchio::computeJointJacobians(model, d, q);
    for (int i = 0; i < 2; ++i) {
      const auto frame = robot_.soleFrame(static_cast<Side>(i));
      pinocchio::getFrameJacobian(model, d, frame, pinocchio::LOCAL, w.Jl[i]);
      pinocchio::getFrameJacobian(model, d, frame, pinocchio::LOCAL_WORLD_ALIGNED, w.Jw[i]);
    }
    for (int i = 0; i < 2; ++i) {
      const pinocchio::SE3 A = footTarget(k, static_cast<Side>(i));  // foothold (stance) or swing target
      // Cone (rows in the anchor's axes; world wrench rotated by R_A^T), scaled by 1/(m g).
      Eigen::Matrix<double, 6, 1> wl;
      wl.head<3>() = A.rotation().transpose() * u.segment<3>(6 * i);
      wl.tail<3>() = A.rotation().transpose() * u.segment<3>(6 * i + 3);
      e.g.segment<16>(kRowCone + 16 * i) = cone_ * wl / mg_;
      e.lg.segment<16>(kRowCone + 16 * i).setConstant(-1.0);
      e.ug.segment<16>(kRowCone + 16 * i).setZero();
      e.mask_lg.segment<16>(kRowCone + 16 * i).setZero();
      e.mask_ug.segment<16>(kRowCone + 16 * i).setConstant(st[i] ? 1.0 : 0.0);
      // Stabilized stance kinematics (sole frame): J v + kc e = 0.
      e_pos[i] = R[i].transpose() * (p[i] - A.translation());
      e_rot[i] = pinocchio::log3(A.rotation().transpose() * R[i]);
      Eigen::Matrix<double, 6, 1> vs = w.Jl[i] * w.v;
      vs.head<3>() += s_.kc * e_pos[i];
      vs.tail<3>() += s_.kc * e_rot[i];
      e.g.segment<6>(kRowStance + 6 * i) = vs;
      e.lg.segment<6>(kRowStance + 6 * i).setZero();
      e.ug.segment<6>(kRowStance + 6 * i).setZero();
      e.mask_lg.segment<6>(kRowStance + 6 * i).setConstant(st[i] ? 1.0 : 0.0);
      e.mask_ug.segment<6>(kRowStance + 6 * i).setConstant(st[i] ? 1.0 : 0.0);
      // Swing: vertical sole velocity tracks zdot_ref + kz (z_ref - z) (swing target, absolute height).
      const double zdot_ref = swing_vel_[ks][static_cast<std::size_t>(i)].z();
      e.g(kRowSwing + i) = w.Jw[i].row(2).dot(w.v) - (zdot_ref + s_.kz * (A.translation().z() - p[i].z()));
      e.lg(kRowSwing + i) = e.ug(kRowSwing + i) = 0.0;
      e.mask_lg(kRowSwing + i) = e.mask_ug(kRowSwing + i) = st[i] ? 0.0 : 1.0;
      // Swing-foot pose tracking (cost, PLAN.md section 4): position to the swing target (world axes),
      // orientation to the target's (log3, sole frame). Soft by design; the vertical motion is also
      // constrained by the swing row above.
      r_swing[i] = p[i] - A.translation();
      if (!st[i])
        e.cost += 0.5 * (r_swing[i].squaredNorm() / (s_.sigma_swing_pos * s_.sigma_swing_pos) +
                         e_rot[i].squaredNorm() / (s_.sigma_swing_ori * s_.sigma_swing_ori));
    }

    if (derivatives) {
      // ---- velocity sensitivities ------------------------------------------------------------------
      const Eigen::Matrix<double, 6, 6> I6 = Eigen::Matrix<double, 6, 6>::Identity();
      w.dv_dh.setZero();
      w.dv_dh.topRows<6>() = w.lu.solve(mass_ * I6);   // m A_b^-1 (a Jacobian block, formed by LU solves)
      w.dv_dvj.setZero();
      w.solve_vj = w.lu.solve(w.Aj);
      w.dv_dvj.topRows<6>() = -w.solve_vj;
      w.dv_dvj.bottomRows(kNj).setIdentity();
      w.qv = q;  // plain vector: called with a Block, these algorithms allocate temporaries (D-053)
      pinocchio::computeCentroidalDynamicsDerivatives(model, d, w.qv, w.v, w.a0, w.dh_dq, w.dhdot_dq, w.dhdot_dv, w.dhdot_da);
      w.dv_dq.setZero();
      w.solve_q = w.lu.solve(w.dh_dq);
      w.dv_dq.topRows<6>() = -w.solve_q;
      w.Jcom = pinocchio::jacobianCenterOfMass(model, d, q, false);
      pinocchio::dIntegrate(model, q, w.dv, w.D0, pinocchio::ARG0);
      pinocchio::dIntegrate(model, q, w.dv, w.D1, pinocchio::ARG1);

      // ---- dynamics Jacobians ----------------------------------------------------------------------
      if (w.step) {
        start.dv_dh = &w.dv_dh;
        start.dv_dq = &w.dv_dq;
        start.dv_dvj = &w.dv_dvj;
        start.Jcom = &w.Jcom;
        start.Jsole[0] = &w.Jw[0];
        start.Jsole[1] = &w.Jw[1];
        w.step->step(s_.integrator, start, x, u, e.f, true, &e.Fx, &e.Fu);
      } else {
        e.Fx.setZero();
        e.Fx.topLeftCorner<6, 6>().setIdentity();
        for (int i = 0; i < 2; ++i) {
          w.jdiff = w.Jw[i].topRows<3>() - w.Jcom;
          e.Fx.block(3, 6, 3, kNv).noalias() += (s_.dt / mass_) * (-skew(f[i])) * w.jdiff;
        }
        e.Fx.block(6, 0, kNv, 6).noalias() = s_.dt * w.D1 * w.dv_dh;
        e.Fx.block(6, 6, kNv, kNv) = w.D0;
        e.Fx.block(6, 6, kNv, kNv).noalias() += s_.dt * w.D1 * w.dv_dq;
        e.Fu.setZero();
        for (int i = 0; i < 2; ++i) {
          e.Fu.block<3, 3>(0, 6 * i) = (s_.dt / mass_) * Matrix3d::Identity();
          e.Fu.block<3, 3>(3, 6 * i) = (s_.dt / mass_) * skew(p[i] - c);
          e.Fu.block<3, 3>(3, 6 * i + 3) = (s_.dt / mass_) * Matrix3d::Identity();
        }
        e.Fu.block(6, 12, kNv, kNj).noalias() = s_.dt * w.D1 * w.dv_dvj;
      }

      // ---- constraint Jacobians ---------------------------------------------------------------------
      e.Gx.setZero();
      e.Gu.setZero();
      pinocchio::computeForwardKinematicsDerivatives(model, d, w.qv, w.v, w.a0);
      for (int i = 0; i < 2; ++i) {
        const auto frame = robot_.soleFrame(static_cast<Side>(i));
        pinocchio::getFrameVelocityDerivatives(model, d, frame, pinocchio::LOCAL, w.dvq_l[i], w.dvv_l[i]);
        const Matrix3d RA = footTarget(k, static_cast<Side>(i)).rotation();
        Eigen::Matrix<double, 16, 6> Ur;
        Ur.leftCols<3>() = cone_.leftCols<3>() * RA.transpose();
        Ur.rightCols<3>() = cone_.rightCols<3>() * RA.transpose();
        e.Gu.block<16, 6>(kRowCone + 16 * i, 6 * i) = Ur / mg_;
        // d e / d dq: position J_lin + [e_pos]x J_ang; rotation Jlog3 J_ang (LOCAL rows).
        Matrix3d Jlog;
        pinocchio::Jlog3(RA.transpose() * R[i], Jlog);
        w.de_dq[i].topRows<3>() = w.Jl[i].topRows<3>();
        w.de_dq[i].topRows<3>().noalias() += skew(e_pos[i]) * w.Jl[i].bottomRows<3>();
        w.de_dq[i].bottomRows<3>().noalias() = Jlog * w.Jl[i].bottomRows<3>();
        const int r = kRowStance + 6 * i;
        e.Gu.block(r, 12, 6, kNj).noalias() = w.Jl[i] * w.dv_dvj;
        e.Gx.block(r, 0, 6, 6).noalias() = w.Jl[i] * w.dv_dh;
        w.tmp6 = w.dvq_l[i];
        w.tmp6.noalias() += w.Jl[i] * w.dv_dq;
        w.tmp6 += s_.kc * w.de_dq[i];
        e.Gx.block(r, 6, 6, kNv) = w.tmp6;
        // Swing row from LOCAL quantities: zdot = e_z^T R (J_lin v). With R(q (+) d) = R Exp(J_ang d):
        //   d/dd = e_z^T R (d(J_lin v)/dq + J_lin dv/dq) - e_z^T R [J_lin v]x J_ang, and dz/dd = (J_LWA)_z.
        // (Using getFrameVelocityDerivatives with LOCAL_WORLD_ALIGNED instead failed the finite-difference
        //  test; most likely a convention mismatch in our use of it -- not investigated, not a library claim.)
        const int rs = kRowSwing + i;
        const Eigen::RowVector3d rz = R[i].row(2);
        const Vector3d a = w.Jl[i].topRows<3>() * w.v;
        w.jz = w.Jw[i].row(2);  // contiguous copy of the strided row (else Eigen copies it into a heap temporary per product)
        e.Gu.block(rs, 12, 1, kNj).noalias() = w.jz * w.dv_dvj;
        e.Gx.block(rs, 0, 1, 6).noalias() = w.jz * w.dv_dh;
        e.Gx.block(rs, 6, 1, kNv).noalias() = rz * w.dvq_l[i].topRows<3>();
        w.row.noalias() = rz * w.Jl[i].topRows<3>();
        // Accumulated in a contiguous row (a strided row destination makes Eigen allocate a temporary): the same kernel
        // on the same initial value, so the same arithmetic (checked bitwise in closed loop, D-053).
        w.grow = e.Gx.block(rs, 6, 1, kNv);
        w.grow.noalias() += w.row * w.dv_dq;
        e.Gx.block(rs, 6, 1, kNv) = w.grow;
        e.Gx.block(rs, 6, 1, kNv).noalias() -= (rz * skew(a)) * w.Jl[i].bottomRows<3>();
        e.Gx.block(rs, 6, 1, kNv) += s_.kz * w.Jw[i].row(2);
      }
    }
  }

  if (derivatives) {
    // ---- cost derivatives (Gauss-Newton) ------------------------------------------------------------
    pinocchio::dDifference(model, x_ref.tail(kNq), q, w.Jd, pinocchio::ARG1);
    e.gx.setZero();
    e.Hxx.setZero();
    for (int i = 0; i < 6; ++i) {
      const double wi2 = tf * wx_(i) * wx_(i);
      e.gx(i) = wi2 * (hb(i) - x_ref(i));
      e.Hxx(i, i) = wi2;
    }
    const auto W2 = (tf * wx_.tail(kNv).array().square()).matrix();
    w.wdq = W2.cwiseProduct(w.dq);
    e.gx.tail(kNv).noalias() = w.Jd.transpose() * w.wdq;
    w.JdW = w.Jd.transpose() * W2.asDiagonal();
    e.Hxx.bottomRightCorner(kNv, kNv).noalias() = w.JdW * w.Jd;
    if (s_.track_com) {  // d c / d dq = J_com (world axes; LOCAL base tangent)
      if (terminal) w.Jcom = pinocchio::jacobianCenterOfMass(model, d, q, false);
      w.wdq.noalias() = w.Jcom.transpose() * r_com;
      e.gx.tail(kNv) += wc2 * w.wdq;
      w.jdiff = wc2 * w.Jcom;
      e.Hxx.bottomRightCorner(kNv, kNv).noalias() += w.Jcom.transpose() * w.jdiff;
    }
    if (!terminal) {
      // Swing-foot tracking: d p / d dq = J_LWA,lin; d log3(R_A^T R) / d dq = Jlog3 J_LOCAL,ang (= de_dq rows 3-5).
      const double wp = 1.0 / (s_.sigma_swing_pos * s_.sigma_swing_pos), wo = 1.0 / (s_.sigma_swing_ori * s_.sigma_swing_ori);
      for (int i = 0; i < 2; ++i) {
        if (stance_[ks][static_cast<std::size_t>(i)]) continue;
        const auto Jp = w.Jw[i].topRows<3>();
        const auto Jo = w.de_dq[i].bottomRows<3>();
        e.gx.tail(kNv).noalias() += wp * Jp.transpose() * r_swing[i];
        e.gx.tail(kNv).noalias() += wo * Jo.transpose() * e_rot[i];
        e.Hxx.bottomRightCorner(kNv, kNv).noalias() += wp * Jp.transpose() * Jp;
        e.Hxx.bottomRightCorner(kNv, kNv).noalias() += wo * Jo.transpose() * Jo;
      }
      e.gu = wu_.array().square().matrix().cwiseProduct(u - u_ref);
      e.Huu.setZero();
      e.Huu.diagonal() = wu_.array().square().matrix();
      e.Hux.setZero();
    }
  }
}

CentroidalOcp::StageDiagnostics CentroidalOcp::stageDiagnostics(int k, const Eigen::VectorXd& x, const Eigen::VectorXd& u) const {
  StageDiagnostics d;
  const auto ks = static_cast<std::size_t>(k);
  const bool terminal = k == s_.N;
  ocp::StageEvaluation e;
  e.allocate(structure(k), kNxq, kNx);
  const Eigen::VectorXd uu = terminal ? Eigen::VectorXd::Zero(kNu) : u;
  evaluate(k, x, uu, false, e);
  const double tf = terminal ? s_.terminal_factor : 1.0;
  const Eigen::VectorXd& xr = x_ref_[ks];
  Eigen::VectorXd dq(robot_.model().nv);
  pinocchio::difference(robot_.model(), xr.tail(kNq), x.tail(kNq), dq);
  auto sq = [](double v) { return v * v; };
  for (int i = 0; i < 3; ++i) {
    d.cost[0] += 0.5 * tf * sq(wx_(i) * (x(i) - xr(i)));
    d.cost[1] += 0.5 * tf * sq(wx_(3 + i) * (x(3 + i) - xr(3 + i)));
    d.cost[2] += 0.5 * tf * sq(wx_(6 + i) * dq(i));
    d.cost[3] += 0.5 * tf * sq(wx_(9 + i) * dq(3 + i));
  }
  for (int i = 6; i < kNv; ++i) d.cost[4] += 0.5 * tf * sq(wx_(6 + i) * dq(i));
  if (s_.track_com) {  // the position group is the CoM's
    pinocchio::Data data(robot_.model());
    d.cost[2] = 0.5 * tf * (pinocchio::centerOfMass(robot_.model(), data, Eigen::VectorXd(x.tail(kNq))) - c_ref_[ks]).squaredNorm() /
                (s_.sigma_pos * s_.sigma_pos);
  }
  if (!terminal) {
    const Eigen::VectorXd& ur = u_ref_[ks];
    for (int f = 0; f < 2; ++f)
      for (int i = 0; i < 3; ++i) {
        d.cost[5] += 0.5 * sq(wu_(6 * f + i) * (uu(6 * f + i) - ur(6 * f + i)));
        d.cost[6] += 0.5 * sq(wu_(6 * f + 3 + i) * (uu(6 * f + 3 + i) - ur(6 * f + 3 + i)));
      }
    for (int i = 12; i < kNu; ++i) d.cost[7] += 0.5 * sq(wu_(i) * (uu(i) - ur(i)));
  }
  double sum = 0.0;
  for (int g = 0; g < 8; ++g) sum += d.cost[static_cast<std::size_t>(g)];
  d.cost[8] = std::max(0.0, e.cost - sum);  // swing-foot pose (the only remaining term)
  if (!terminal) {
    for (int r = kRowCone; r < kRowCone + 32; ++r)
      if (e.mask_ug(r) > 0.0 && e.g(r) > e.ug(r) - 1e-5) ++d.cone_active;
    for (int i = 0; i < kNj; ++i) {
      const int r = 12 + i;
      if (uu(r) < e.lbu(r) + 1e-4 || uu(r) > e.ubu(r) - 1e-4) ++d.joint_velocity_active;
    }
    for (int f = 0; f < 2; ++f) {
      const int r = 6 * f + 2;
      if (stance_[ks][static_cast<std::size_t>(f)] && std::isfinite(e.ubu(r)) && uu(r) > e.ubu(r) - 1e-3) ++d.normal_force_cap_active;
    }
  }
  if (k > 0)
    for (Eigen::Index i = 0; i < e.xb.size(); ++i)
      if (e.xb(i) < e.lbx(i) + 1e-4 || e.xb(i) > e.ubx(i) - 1e-4) ++d.joint_position_active;
  return d;
}

}  // namespace hc::mpc
