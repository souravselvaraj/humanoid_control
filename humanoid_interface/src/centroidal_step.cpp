#include "humanoid_interface/centroidal_step.hpp"

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/centroidal-derivatives.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/spatial/explog.hpp>

#include <Eigen/Geometry>
#include <Eigen/LU>

#include <stdexcept>

namespace hc::mpc {

using Eigen::Matrix3d;
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;

namespace {
constexpr int kNv = 29, kNq = 30, kNj = 23;
const Vector3d kG(0.0, 0.0, -9.81);

Matrix3d skew(const Vector3d& a) {
  Matrix3d S;
  S << 0, -a.z(), a.y(), a.z(), 0, -a.x(), -a.y(), a.x(), 0;
  return S;
}
Matrix3d rightJacobian(const Vector3d& w) {  // exp(w + dw) = exp(w) exp(J_r dw)
  Matrix3d J;
  pinocchio::Jexp3(w, J);
  return J;
}
void setRotation(VectorXd& x, const Matrix3d& R) {
  Eigen::Quaterniond r(R);
  r.normalize();
  x.segment<4>(9) << r.x(), r.y(), r.z(), r.w();  // Pinocchio (x, y, z, w); x = (hbar 6, p 3, quat 4, q_j 23)
}
}  // namespace

const char* toString(Integrator i) {
  switch (i) {
    case Integrator::Euler: return "euler";
    case Integrator::Midpoint: return "midpoint";
    case Integrator::Analytic: return "analytic";
    case Integrator::Hybrid: return "hybrid";
  }
  return "unknown";
}
Integrator integratorFromString(const std::string& s) {
  for (Integrator i : {Integrator::Euler, Integrator::Midpoint, Integrator::Analytic, Integrator::Hybrid})
    if (s == toString(i)) return i;
  throw std::invalid_argument("unknown integrator " + s + " (euler | midpoint | analytic | hybrid)");
}

CentroidalStep::CentroidalStep(const model::RobotModel& robot, double dt)
    : robot_(robot), dt_(dt), mass_(robot.mass()), data_(robot.model()), data_end_(robot.model()) {
  qb_ = pinocchio::neutral(robot.model());  // the identity base pose
  q1_ = qb_;
  vb_ = a0_ = v_ = dv_ = VectorXd::Zero(kNv);
  xm_ = VectorXd::Zero(36);
  dh_dq_ = dhdot_dq_ = dhdot_dv_ = dhdot_da_ = MatrixXd::Zero(6, kNv);
  for (auto& J : Jsole_) J = MatrixXd::Zero(6, kNv);
  Jcom_ = MatrixXd::Zero(3, kNv);
  dvx_ = dvu_ = MatrixXd::Zero(kNv, 35);
  dxmx_ = dxmu_ = Mx_ = Mu_ = MatrixXd::Zero(35, 35);
  D0_ = D1_ = MatrixXd::Zero(kNv, kNv);
  solve_.setZero(6, 35);
}

Vector3d CentroidalStep::angularMomentum(double t, double mass, const StageStart& s, const VectorXd& x, const VectorXd& u) {
  const Vector3d v0 = x.head<3>(), F = u.segment<3>(0) + u.segment<3>(6), a = kG + F / mass;
  Vector3d N = Vector3d::Zero();
  for (int i = 0; i < 2; ++i) N += (s.sole[i] - s.com).cross(Vector3d(u.segment<3>(6 * i))) + u.segment<3>(6 * i + 3);
  return x.segment<3>(3) + (t / mass) * N - (t * t / (2.0 * mass)) * v0.cross(F) + (t * t * t / 6.0) * a.cross(kG);
}

void CentroidalStep::angularMomentumDerivative(double t, const StageStart& s, const VectorXd& x, const VectorXd& u) {
  const Vector3d v0 = x.head<3>(), F = u.segment<3>(0) + u.segment<3>(6);
  dlx_.setZero();
  dlu_.setZero();
  dlx_.block<3, 3>(0, 3).setIdentity();
  dlx_.block<3, 3>(0, 0) = (t * t / (2.0 * mass_)) * skew(F);  // -(t^2/2m) dv x F = (t^2/2m) F x dv
  for (int i = 0; i < 2; ++i) {
    const Vector3d f = u.segment<3>(6 * i);
    Jcom_ = s.Jsole[i]->topRows<3>() - *s.Jcom;
    dlx_.rightCols<kNv>().noalias() -= (t / mass_) * skew(f) * Jcom_;  // (dp - dc) x f = -f x (dp - dc)
    dlu_.block<3, 3>(0, 6 * i) = (t / mass_) * skew(s.sole[i] - s.com) - (t * t / (2.0 * mass_)) * skew(v0) - (t * t * t / (6.0 * mass_)) * skew(kG);
    dlu_.block<3, 3>(0, 6 * i + 3) = (t / mass_) * Matrix3d::Identity();
  }
}

void CentroidalStep::structured(bool midpoint, const StageStart& s, const VectorXd& x, const VectorXd& u, VectorXd& x1, bool derivatives, MatrixXd* Fx,
                                MatrixXd* Fu) {
  const auto& m = robot_.model();
  const double T = dt_, h = 0.5 * dt_;
  const auto vj = u.tail<kNj>();
  const Vector3d v0 = x.head<3>(), F = u.segment<3>(0) + u.segment<3>(6), a = kG + F / mass_;
  const Vector3d w0 = s.v->segment<3>(3);
  Matrix3d Rm, Im;
  Vector3d w = w0, Lm = Vector3d::Zero();
  Eigen::PartialPivLU<Matrix3d> lu;
  if (midpoint) {
    Rm = s.R * pinocchio::exp3(Vector3d(h * w0));
    qb_.tail<kNj>() = x.tail<kNj>() + h * vj;
    pinocchio::computeCentroidalMap(m, data_, qb_);
    Im = data_.Ag.block<3, 3>(3, 3);
    H_ = data_.Ag.block<3, kNj>(3, 6);
    Lm = Rm.transpose() * (mass_ * angularMomentum(h, mass_, s, x, u));
    lu.compute(Im);
    w = lu.solve(Vector3d(Lm - H_ * vj));
  }
  const Matrix3d R1 = s.R * pinocchio::exp3(Vector3d(T * w));
  q1_.tail<kNj>() = x.tail<kNj>() + T * vj;
  const Vector3d r1 = pinocchio::centerOfMass(m, data_end_, q1_, false);  // base frame (q1_ has the identity base pose)
  const Vector3d c1 = s.com + T * v0 + 0.5 * T * T * a;
  x1.resize(36);
  x1.head<3>() = v0 + T * a;
  x1.segment<3>(3) = angularMomentum(T, mass_, s, x, u);
  x1.segment<3>(6) = c1 - R1 * r1;
  setRotation(x1, R1);
  x1.tail<kNj>() = q1_.tail<kNj>();
  if (!derivatives) return;

  // ---- derivatives -------------------------------------------------------------------------------------------
  const Matrix3d I3 = Matrix3d::Identity();
  dw0x_.leftCols<6>() = s.dv_dh->middleRows<3>(3);
  dw0x_.rightCols<kNv>() = s.dv_dq->middleRows<3>(3);
  dw0u_.leftCols<12>().setZero();
  dw0u_.rightCols<kNj>() = s.dv_dvj->middleRows<3>(3);
  if (midpoint) {
    const Matrix3d E = pinocchio::exp3(Vector3d(h * w0)), Jr = h * rightJacobian(h * w0);
    dthx_.noalias() = Jr * dw0x_;
    dthx_.block<3, 3>(0, 9) += E.transpose();  // tangent columns: hbar 0-5, base lin 6-8, base ang 9-11, joints 12-34
    dthu_.noalias() = Jr * dw0u_;
    angularMomentumDerivative(h, s, x, u);
    vb_.setZero();
    vb_.segment<3>(3) = w;
    vb_.tail<kNj>() = vj;
    pinocchio::computeCentroidalDynamicsDerivatives(m, data_, qb_, vb_, a0_, dh_dq_, dhdot_dq_, dhdot_dv_, dhdot_da_);
    D_ = dh_dq_.block<3, kNj>(3, 6);
    const Matrix3d RtM = mass_ * Rm.transpose(), Ls = skew(Lm);
    dwx_.noalias() = RtM * dlx_;
    dwx_.noalias() += Ls * dthx_;
    dwx_.rightCols<kNj>() -= D_;
    dwu_.noalias() = RtM * dlu_;
    dwu_.noalias() += Ls * dthu_;
    dwu_.rightCols<kNj>() -= H_ + h * D_;
    dwx_ = lu.solve(dwx_).eval();
    dwu_ = lu.solve(dwu_).eval();
  } else {
    dwx_ = dw0x_;
    dwu_ = dw0u_;
  }
  const Matrix3d E1 = pinocchio::exp3(Vector3d(T * w)), Jr1 = T * rightJacobian(T * w);
  dt1x_.noalias() = Jr1 * dwx_;
  dt1x_.block<3, 3>(0, 9) += E1.transpose();
  dt1u_.noalias() = Jr1 * dwu_;
  Jcom_ = pinocchio::jacobianCenterOfMass(m, data_end_, q1_, false);
  Jr1_ = Jcom_.rightCols<kNj>();  // d r / d q_j at the end (base frame)
  const Matrix3d R1t = R1.transpose(), r1s = skew(r1);
  dpx_.setZero();
  dpx_.leftCols<3>() = T * R1t;
  dpx_.rightCols<kNv>().noalias() = R1t * *s.Jcom;
  dpx_.noalias() += r1s * dt1x_;
  dpx_.rightCols<kNj>() -= Jr1_;
  dpu_.setZero();
  for (int i = 0; i < 2; ++i) dpu_.block<3, 3>(0, 6 * i) = (0.5 * T * T / mass_) * R1t;
  dpu_.noalias() += r1s * dt1u_;
  dpu_.rightCols<kNj>() -= T * Jr1_;
  angularMomentumDerivative(T, s, x, u);
  Fx->setZero(35, 35);
  Fu->setZero(35, 35);
  Fx->block<3, 3>(0, 0) = I3;
  for (int i = 0; i < 2; ++i) Fu->block<3, 3>(0, 6 * i) = (T / mass_) * I3;
  Fx->middleRows<3>(3) = dlx_;
  Fu->middleRows<3>(3) = dlu_;
  Fx->middleRows<3>(6) = dpx_;
  Fu->middleRows<3>(6) = dpu_;
  Fx->middleRows<3>(9) = dt1x_;
  Fu->middleRows<3>(9) = dt1u_;
  Fx->block<kNj, kNj>(12, 12).setIdentity();
  Fu->block<kNj, kNj>(12, 12) = T * MatrixXd::Identity(kNj, kNj);
}

// The OCP's vector field evaluated once more at x_0 (+) (T/2) f(x_0, u).
void CentroidalStep::fullMidpoint(const StageStart& s, const VectorXd& x, const VectorXd& u, VectorXd& x1, bool derivatives, MatrixXd* Fx, MatrixXd* Fu) {
  const auto& m = robot_.model();
  const double T = dt_, h = 0.5 * dt_;
  auto hdot = [&](const Vector3d& c, const Vector3d p[2]) {
    Eigen::Matrix<double, 6, 1> d;
    d << kG, Vector3d::Zero();
    for (int i = 0; i < 2; ++i) {
      const Vector3d f = u.segment<3>(6 * i);
      d.head<3>() += f / mass_;
      d.tail<3>() += ((p[i] - c).cross(f) + u.segment<3>(6 * i + 3)) / mass_;
    }
    return d;
  };
  xm_.head<6>() = x.head<6>() + h * hdot(s.com, s.sole);
  dv_ = h * *s.v;
  pinocchio::integrate(m, x.tail<kNq>(), dv_, xm_.tail<kNq>());
  const VectorXd qm = xm_.tail<kNq>();
  pinocchio::computeCentroidalMap(m, data_, qm);
  pinocchio::updateFramePlacements(m, data_);
  const Vector3d cm = data_.com[0];
  Vector3d pm[2];
  for (int i = 0; i < 2; ++i) pm[i] = data_.oMf[robot_.soleFrame(static_cast<model::Side>(i))].translation();
  const Eigen::Matrix<double, 6, 6> Ab = data_.Ag.leftCols<6>();
  const Eigen::PartialPivLU<Eigen::Matrix<double, 6, 6>> lu(Ab);
  const MatrixXd Aj = data_.Ag.rightCols(kNj);
  Eigen::Matrix<double, 6, 1> rhs = mass_ * xm_.head<6>();
  rhs.noalias() -= Aj * u.tail<kNj>();
  v_.head<6>() = lu.solve(rhs);
  v_.tail<kNj>() = u.tail<kNj>();
  x1.resize(36);
  x1.head<6>() = x.head<6>() + T * hdot(cm, pm);
  dv_ = T * v_;
  pinocchio::integrate(m, x.tail<kNq>(), dv_, x1.tail<kNq>());
  if (!derivatives) return;
  const Matrix3d I3 = Matrix3d::Identity();
  // d hbar_dot / d(q, u) at given com, soles and Jacobians: rows 3-5 (angular) and 0-2 (linear).
  auto momentum = [&](const Vector3d& c, const Vector3d p[2], const MatrixXd& Jc, const MatrixXd* const Js[2], MatrixXd& X, MatrixXd& U) {
    X.setZero(6, kNv);
    U.setZero(6, 35);
    for (int i = 0; i < 2; ++i) {
      X.bottomRows<3>().noalias() -= (1.0 / mass_) * skew(u.segment<3>(6 * i)) * (Js[i]->topRows<3>() - Jc);
      U.block<3, 3>(0, 6 * i) = I3 / mass_;
      U.block<3, 3>(3, 6 * i) = skew(p[i] - c) / mass_;
      U.block<3, 3>(3, 6 * i + 3) = I3 / mass_;
    }
  };
  MatrixXd X, U;
  const MatrixXd* js0[2] = {s.Jsole[0], s.Jsole[1]};
  momentum(s.com, s.sole, *s.Jcom, js0, X, U);
  // d x_m
  dxmx_.setZero();
  dxmu_.setZero();
  dxmx_.topLeftCorner<6, 6>().setIdentity();
  dxmx_.topRightCorner(6, kNv) = h * X;
  dxmu_.topRows<6>() = h * U;
  dv_ = h * *s.v;
  pinocchio::dIntegrate(m, x.tail<kNq>(), dv_, D0_, pinocchio::ARG0);
  pinocchio::dIntegrate(m, x.tail<kNq>(), dv_, D1_, pinocchio::ARG1);
  dvx_.leftCols(6) = *s.dv_dh;
  dvx_.rightCols(kNv) = *s.dv_dq;
  dvu_.leftCols(12).setZero();
  dvu_.rightCols(kNj) = *s.dv_dvj;
  dxmx_.bottomRows(kNv).noalias() = h * D1_ * dvx_;
  dxmx_.bottomRightCorner(kNv, kNv) += D0_;
  dxmu_.bottomRows(kNv).noalias() = h * D1_ * dvu_;
  // the field's derivative at the midpoint
  pinocchio::computeCentroidalDynamicsDerivatives(m, data_, qm, v_, a0_, dh_dq_, dhdot_dq_, dhdot_dv_, dhdot_da_);
  MatrixXd dvm_x = MatrixXd::Zero(kNv, 35), dvm_u = MatrixXd::Zero(kNv, 35);
  dvm_x.topLeftCorner<6, 6>() = lu.solve(mass_ * Eigen::Matrix<double, 6, 6>::Identity());
  dvm_x.topRightCorner(6, kNv) = -lu.solve(dh_dq_);
  dvm_u.topRightCorner(6, kNj) = -lu.solve(Aj);
  dvm_u.bottomRightCorner(kNj, kNj).setIdentity();
  Jcom_ = pinocchio::jacobianCenterOfMass(m, data_, qm, false);
  pinocchio::computeJointJacobians(m, data_, qm);
  pinocchio::updateFramePlacements(m, data_);
  for (int i = 0; i < 2; ++i) {
    Jsole_[i].setZero();
    pinocchio::getFrameJacobian(m, data_, robot_.soleFrame(static_cast<model::Side>(i)), pinocchio::LOCAL_WORLD_ALIGNED, Jsole_[i]);
  }
  const MatrixXd* jsm[2] = {&Jsole_[0], &Jsole_[1]};
  momentum(cm, pm, Jcom_, jsm, X, U);
  // x_1 = (hbar_0 + T hdot(q_m, u), q_0 (+) T v_m)
  Fx->setZero(35, 35);
  Fu->setZero(35, 35);
  Fx->topLeftCorner<6, 6>().setIdentity();
  Fx->topRows(6).noalias() += T * X * dxmx_.bottomRows(kNv);
  Fu->topRows(6) = T * U;
  Fu->topRows(6).noalias() += T * X * dxmu_.bottomRows(kNv);
  Mx_.resize(kNv, 35);
  Mu_.resize(kNv, 35);
  Mx_.noalias() = dvm_x * dxmx_;
  Mu_.noalias() = dvm_x * dxmu_;
  Mu_ += dvm_u;
  dv_ = T * v_;
  pinocchio::dIntegrate(m, x.tail<kNq>(), dv_, D0_, pinocchio::ARG0);
  pinocchio::dIntegrate(m, x.tail<kNq>(), dv_, D1_, pinocchio::ARG1);
  Fx->bottomRows(kNv).noalias() = T * D1_ * Mx_;
  Fx->bottomRightCorner(kNv, kNv) += D0_;
  Fu->bottomRows(kNv).noalias() = T * D1_ * Mu_;
}

void CentroidalStep::step(Integrator method, const StageStart& s, const VectorXd& x, const VectorXd& u, VectorXd& x1, bool derivatives, MatrixXd* Fx,
                          MatrixXd* Fu) {
  switch (method) {
    case Integrator::Euler: throw std::logic_error("CentroidalStep: the Euler step is the OCP's own");
    case Integrator::Midpoint: return fullMidpoint(s, x, u, x1, derivatives, Fx, Fu);
    case Integrator::Analytic: return structured(false, s, x, u, x1, derivatives, Fx, Fu);
    case Integrator::Hybrid: return structured(true, s, x, u, x1, derivatives, Fx, Fu);
  }
}

}  // namespace hc::mpc
