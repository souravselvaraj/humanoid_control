// Shadow re-solves of the WBC at perturbed base tilt (D-058; diagnostics): at one tick, identical references and anchors,
// the solution at +-eps roll and pitch (pivot: stance soles), for all pose terms together and one at a time. The torque
// change is also pushed through the rigid-contact forward dynamics of the true robot: what the plant would do with it.
#pragma once

#include "humanoid_wbc/sensitivity.hpp"
#include "humanoid_wbc/whole_body_controller.hpp"
#include "state_error.hpp"

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/jacobian.hpp>

#include <cstdio>

namespace hc::apps {

class TiltSensitivity {
 public:
  TiltSensitivity(const model::RobotModel& robot, std::FILE* f) : robot_(robot), d_(robot.model()), f_(f) {
    std::fprintf(f_, "t,contact_l,contact_r,axis,term,eps,ok,dtau_norm,dtau_max,dtau_joint,dcom_x,dcom_y,dcom_z,dw_x,dw_y,dw_z,dfx,dfy,dfz,"
                     "dmx,dmy,dmz,active_changes,n_active,kkt_dtau_err,pdcom_x,pdcom_y,pdcom_z\n");
  }
  // Uses the controller's WBC right after its tick; the nominal problem is solved again last, so its state (and the next
  // tick) is the one the controller left.
  void sample(double t, wbc::WholeBodyController& w, const Eigen::VectorXd& q, const Eigen::VectorXd& v, const std::array<double, 2>& conf,
              const std::vector<double>& eps_list) {
    const Eigen::VectorXd* keep_q = w.diag_q;
    const unsigned keep_terms = w.diag_terms;
    const bool weighted = w.settings().mode == wbc::WbcMode::Weighted;
    w.diag_q = nullptr;
    const wbc::WbcOutput n0 = w.solve(q, v, t);
    if (n0.ok) {
      prepare(w, q);
      const Eigen::Vector3d pv = stancePivot(robot_, d2(), q, conf);
      const Eigen::Matrix3d R = quatRot(q);
      const double yaw = std::atan2(R(1, 0), R(0, 0));
      const Eigen::Matrix3d Rz = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      wbc::WbcProblemData p0;
      std::vector<signed char> a0;
      const Eigen::VectorXd c0 = *w.lastProblem().Cs * *w.lastProblem().zs;
      const Eigen::VectorXd l0 = *w.lastProblem().l, u0 = *w.lastProblem().u;
      if (weighted) p0 = wbc::WbcProblemData::capture(w.lastProblem());
      a0 = activity(c0, l0, u0);
      int n_active = 0;
      for (auto a : a0) n_active += a != 0;
      for (int axis = 0; axis < 2; ++axis) {
        for (const double eps : eps_list) {
          const unsigned terms[] = {wbc::kPoseAll, wbc::kPoseGravity, wbc::kPoseContactPos, wbc::kPoseContactOri, wbc::kPoseCom,
                                    wbc::kPoseBase, wbc::kPoseMomentum, wbc::kPoseWrench, wbc::kPoseSwing};
          static const char* names[] = {"all", "gravity", "cpos", "cori", "com", "base", "momentum", "wrench", "swing"};
          for (std::size_t k = 0; k < (eps == eps_list.front() ? 9u : 1u); ++k) {
            Eigen::VectorXd tau[2], a[2], g[2], e[2];
            Eigen::Matrix<double, 6, 1> lam[2] = {Eigen::Matrix<double, 6, 1>::Zero(), Eigen::Matrix<double, 6, 1>::Zero()};
            bool ok = true;
            int changes = 0;
            for (int s = 0; s < 2; ++s) {
              const Eigen::Matrix3d E = pinocchio::exp3(Eigen::Vector3d(Rz * ((s ? -eps : eps) * Eigen::Vector3d::Unit(axis))));
              qe_ = q;
              qe_.head<3>() = pv + E * (q.head<3>() - pv);
              setQuat(qe_, E * R);
              w.diag_q = &qe_;
              w.diag_terms = terms[k];
              const auto& o = w.solve(q, v, t);
              ok = ok && o.ok;
              if (!o.ok) break;
              tau[s] = o.tau;
              a[s] = o.a;
              for (const auto& ww : o.wrench) lam[s] += ww;
              const auto pr = w.lastProblem();
              const auto as = activity(*pr.Cs * *pr.zs, *pr.l, *pr.u);
              for (std::size_t i = 0; i < as.size(); ++i) changes += as[i] != a0[i];
              if (weighted && k == 0) {
                const auto pd = wbc::WbcProblemData::capture(pr);
                g[s] = pd.g;
                e[s] = pd.e;
              }
            }
            w.diag_q = nullptr;
            if (!ok) {
              std::fprintf(f_, "%.3f,%d,%d,%s,%s,%.4g,0\n", t, w.contactActive(0), w.contactActive(1), axis ? "pitch" : "roll", names[k], eps);
              continue;
            }
            const double h = 1.0 / (2.0 * eps);
            const Eigen::VectorXd dtau = h * (tau[0] - tau[1]), da = h * (a[0] - a[1]);
            Eigen::Index jmax = 0;
            const double mx = dtau.cwiseAbs().maxCoeff(&jmax);
            double kkt = std::nan("");
            if (weighted && k == 0) {
              const Eigen::VectorXd dz = wbc::fixedActiveSetSensitivity(p0, h * (g[0] - g[1]), h * (e[0] - e[1]), wbc::activeRows(p0));
              kkt = (p0.D.tail(23).cwiseProduct(dz.tail(23)) - dtau).norm() / std::max(1e-9, dtau.norm());
            }
            // The plant's response to the torque change (feet fixed, rigid): and the resulting contact wrench change.
            const Eigen::VectorXd rhs = (Eigen::VectorXd(29 + nc_) << Eigen::VectorXd::Zero(6), dtau, Eigen::VectorXd::Zero(nc_)).finished();
            const Eigen::VectorXd y = K_.solve(rhs);
            const Eigen::VectorXd pa = y.head(29);
            const Eigen::Vector3d pcom = Rz.transpose() * (Jcom_ * pa), mcom = Rz.transpose() * (Jcom_ * da), pw = Rz.transpose() * (Jb_ * pa);
            Eigen::Matrix<double, 6, 1> dl = Eigen::Matrix<double, 6, 1>::Zero();
            for (int c = 0; c < nc_ / 6; ++c) dl += -y.segment<6>(29 + 6 * c);  // M a - J^T lambda = ..., unknown ordered (a, -lambda)
            dl.head<3>() = (Rz.transpose() * dl.head<3>()).eval();
            dl.tail<3>() = (Rz.transpose() * dl.tail<3>()).eval();
            std::fprintf(f_, "%.3f,%d,%d,%s,%s,%.4g,1,%.5g,%.5g,%s,%.5g,%.5g,%.5g,%.5g,%.5g,%.5g,%.5g,%.5g,%.5g,%.5g,%.5g,%.5g,%d,%d,%.3g,%.5g,%.5g,%.5g\n", t,
                         w.contactActive(0), w.contactActive(1), axis ? "pitch" : "roll", names[k], eps, dtau.norm(), mx,
                         robot_.jointNames()[static_cast<std::size_t>(jmax)].c_str(), mcom(0), mcom(1), mcom(2), pw(0), pw(1), pw(2), dl(0), dl(1), dl(2),
                         dl(3), dl(4), dl(5), changes, n_active, kkt, pcom(0), pcom(1), pcom(2));
          }
        }
      }
    }
    w.diag_q = keep_q;
    w.diag_terms = keep_terms;
    w.solve(q, v, t);
  }

 private:
  static std::vector<signed char> activity(const Eigen::VectorXd& c, const Eigen::VectorXd& l, const Eigen::VectorXd& u) {
    std::vector<signed char> a(static_cast<std::size_t>(c.size()), 0);
    for (Eigen::Index i = 0; i < c.size(); ++i) {
      if (u(i) < qp::kInf && u(i) - c(i) <= 1e-6 * (1.0 + std::abs(u(i)))) a[static_cast<std::size_t>(i)] = 1;
      else if (l(i) > -qp::kInf && c(i) - l(i) <= 1e-6 * (1.0 + std::abs(l(i)))) a[static_cast<std::size_t>(i)] = -1;
    }
    return a;
  }
  pinocchio::Data& d2() { return d_; }
  void prepare(const wbc::WholeBodyController& w, const Eigen::VectorXd& q) {
    const auto& m = robot_.model();
    pinocchio::crba(m, d_, q);
    Eigen::MatrixXd M = d_.M;
    M.triangularView<Eigen::StrictlyLower>() = M.transpose().triangularView<Eigen::StrictlyLower>();
    pinocchio::computeJointJacobians(m, d_, q);
    pinocchio::framesForwardKinematics(m, d_, q);
    nc_ = 6 * ((w.contactActive(0) ? 1 : 0) + (w.contactActive(1) ? 1 : 0));
    Eigen::MatrixXd K = Eigen::MatrixXd::Zero(29 + nc_, 29 + nc_);
    K.topLeftCorner(29, 29) = M;
    int r = 29;
    for (int i = 0; i < 2; ++i) {
      if (!w.contactActive(i)) continue;
      Eigen::Matrix<double, 6, Eigen::Dynamic> J = Eigen::Matrix<double, 6, Eigen::Dynamic>::Zero(6, 29);
      pinocchio::getFrameJacobian(m, d_, robot_.soleFrame(static_cast<model::Side>(i)), pinocchio::LOCAL_WORLD_ALIGNED, J);
      K.block(r, 0, 6, 29) = J;
      K.block(0, r, 29, 6) = J.transpose();
      r += 6;
    }
    K_.compute(K);  // rank-revealing: double support has a closed loop
    Jcom_ = pinocchio::jacobianCenterOfMass(m, d_, q, false);
    Eigen::Matrix<double, 6, Eigen::Dynamic> Jp = Eigen::Matrix<double, 6, Eigen::Dynamic>::Zero(6, 29);
    pinocchio::getFrameJacobian(m, d_, m.getFrameId("pelvis"), pinocchio::LOCAL_WORLD_ALIGNED, Jp);
    Jb_ = Jp.bottomRows<3>();
  }
  const model::RobotModel& robot_;
  pinocchio::Data d_;
  std::FILE* f_;
  Eigen::VectorXd qe_;
  Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> K_;
  Eigen::MatrixXd Jcom_, Jb_;
  int nc_ = 0;
};

}  // namespace hc::apps
