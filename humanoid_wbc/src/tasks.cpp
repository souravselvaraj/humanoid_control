#include "humanoid_wbc/tasks.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/spatial/explog.hpp>

#include <stdexcept>

namespace hc::wbc {

namespace {
pinocchio::FrameIndex frameId(const pinocchio::Model& m, const std::string& frame) {
  if (!m.existFrame(frame)) throw std::invalid_argument("WBC task: unknown frame " + frame);
  return m.getFrameId(frame);
}
}  // namespace

// ---- frame position --------------------------------------------------------------------------------------
FramePositionTask::FramePositionTask(const std::string& name, const pinocchio::Model& m, const std::string& frame, double p_gain,
                                     double d_gain)
    : Task(name, 3), kp(p_gain), kd(d_gain), frame_(frameId(m, frame)), J_(6, m.nv) {}

void FramePositionTask::update(const WbcState& s) {
  resize(s);
  J_.setZero();
  pinocchio::getFrameJacobian(*s.model, *s.data, frame_, pinocchio::LOCAL_WORLD_ALIGNED, J_);
  const Eigen::Vector3d p = s.data->oMf[frame_].translation();
  const Eigen::Vector3d v = J_.topRows<3>() * s.v;
  const Eigen::Vector3d drift = pinocchio::getFrameClassicalAcceleration(*s.model, *s.data, frame_, pinocchio::LOCAL_WORLD_ALIGNED).linear();
  error = p_ref - p;
  A.leftCols(s.nv) = J_.topRows<3>();
  b = a_ref + kp * error + kd * (v_ref - v) - drift;
}

// ---- frame orientation -----------------------------------------------------------------------------------
FrameOrientationTask::FrameOrientationTask(const std::string& name, const pinocchio::Model& m, const std::string& frame, double p_gain,
                                           double d_gain)
    : Task(name, 3), kp(p_gain), kd(d_gain), frame_(frameId(m, frame)), J_(6, m.nv) {}

void FrameOrientationTask::update(const WbcState& s) {
  resize(s);
  J_.setZero();
  pinocchio::getFrameJacobian(*s.model, *s.data, frame_, pinocchio::LOCAL_WORLD_ALIGNED, J_);
  const Eigen::Matrix3d& R = s.data->oMf[frame_].rotation();
  const Eigen::Vector3d w = J_.bottomRows<3>() * s.v;
  const Eigen::Vector3d drift = pinocchio::getFrameClassicalAcceleration(*s.model, *s.data, frame_, pinocchio::LOCAL_WORLD_ALIGNED).angular();
  error = pinocchio::log3(Eigen::Matrix3d(R_ref * R.transpose()));  // world-frame rotation from R to R_ref
  A.leftCols(s.nv) = J_.bottomRows<3>();
  b = dw_ref + kp * error + kd * (w_ref - w) - drift;
}

// ---- centre of mass --------------------------------------------------------------------------------------
void ComTask::update(const WbcState& s) {
  resize(s);
  const Eigen::Vector3d c = s.data->com[0], dc = s.data->vcom[0], drift = s.data->acom[0];  // acom at a = 0
  error = c_ref - c;
  A.leftCols(s.nv) = s.data->Jcom;
  b = ddc_ref + kp * error + kd * (dc_ref - dc) - drift;
}

// ---- centroidal momentum ---------------------------------------------------------------------------------
void MomentumTask::update(const WbcState& s) {
  resize(s);
  const Eigen::Matrix<double, 6, 1> h = s.data->Ag * s.v;
  const Eigen::Matrix<double, 6, 1> drift = s.data->dAg * s.v;
  A.leftCols(s.nv) = s.data->Ag;
  b = hdot_ref + gain.cwiseProduct(h_ref - h) - drift;
}

// ---- posture ---------------------------------------------------------------------------------------------
PostureTask::PostureTask(const std::string& name, std::vector<int> joints, double p_gain, double d_gain)
    : Task(name, static_cast<int>(joints.size())), kp(p_gain), kd(d_gain), joints_(std::move(joints)) {
  q_ref.setZero(dim());
  dq_ref.setZero(dim());
  ddq_ref.setZero(dim());
}

JointLimitRecoveryTask::JointLimitRecoveryTask(const std::string& name, const Eigen::VectorXd& q_min, const Eigen::VectorXd& q_max,
                                               double p_gain, double d_gain, double brake_acc, double max_acc, double weight_active)
    : Task(name, static_cast<int>(q_min.size())), kp(p_gain), kd(d_gain), a_brake(brake_acc), a_max(max_acc), w_active(weight_active),
      q_min_(q_min), q_max_(q_max) {
  weight.setZero();
  enabled = Eigen::VectorXd::Ones(q_min.size());
}

void JointLimitRecoveryTask::update(const WbcState& s) {
  resize(s);
  active_rows = 0;
  for (int j = 0; j < dim(); ++j) {
    const int iq = 7 + j, iv = 6 + j;
    const double q = s.q(iq), v = s.v(iv);
    const double du = q_max_(j) - q, dl = q - q_min_(j);
    const bool upper = du < dl;  // the nearer limit
    const double d = upper ? du : dl, v_out = upper ? v : -v, sgn = upper ? 1.0 : -1.0;
    A(j, iv) = 1.0;
    b(j) = 0.0;
    weight(j) = 0.0;
    double a_out = 0.0;
    bool need = false;
    if (d < 0.0) {  // beyond the limit: back into the range, braking the outward velocity
      a_out = -kp * (-d) - kd * v_out;
      need = true;
    } else if (v_out > 0.0 && v_out * v_out / (2.0 * a_brake) >= d) {  // the stopping distance reaches the limit
      a_out = -v_out * v_out / (2.0 * std::max(d, 1e-4));
      need = true;
    }
    if (need && enabled(j) > 0.0) {
      b(j) = sgn * std::max(a_out, -a_max);
      weight(j) = w_active;
      ++active_rows;
    }
  }
}

void PostureTask::update(const WbcState& s) {
  resize(s);
  for (int i = 0; i < dim(); ++i) {
    const int j = joints_[static_cast<std::size_t>(i)];
    const int iq = 7 + j, iv = 6 + j;  // free-flyer root: actuated joint j at q index 7 + j, v index 6 + j
    A(i, iv) = 1.0;
    b(i) = ddq_ref(i) + kp * (q_ref(i) - s.q(iq)) + kd * (dq_ref(i) - s.v(iv));
  }
}

// ---- contact wrench --------------------------------------------------------------------------------------
void WrenchTask::update(const WbcState& s) {
  resize(s);
  const int off = s.contact_offset[static_cast<std::size_t>(contact)];
  if (off < 0) {  // inactive contact: its wrench is zero by construction; no rows to track
    b.setZero();
    return;
  }
  A.block(0, off, dim(), dim()).setIdentity();
  b = lambda_ref;
}

// ---- torque, acceleration --------------------------------------------------------------------------------
void TorqueTask::update(const WbcState& s) {
  resize(s);
  A.block(0, s.tau_offset, s.nj, s.nj).setIdentity();
  b = tau_ref;
}

void AccelerationTask::update(const WbcState& s) {
  resize(s);
  A.leftCols(s.nv).setIdentity();
  b.setZero();
}

}  // namespace hc::wbc
