// Bias-aware error-state EKF (MATHEMATICS §15, D-048): analytic transition and measurement Jacobians against finite
// differences on SO(3) x R^18, gyro-bias estimation on recorded standing data with an injected bias (against the
// baseline KF on the same data), and the robustness behaviour shared with the KF (D-040).
#include "humanoid_common/config.hpp"
#include "humanoid_controllers/wbc_demo_controller.hpp"
#include "humanoid_estimation/error_state_ekf.hpp"
#include "humanoid_estimation/kinematic_kf.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mujoco/simulator.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <vector>

using namespace hc;
using Ekf = estimation::ErrorStateEkf;

namespace {

const model::RobotModel& robot() {
  static const model::RobotModel r(std::string(HC_G1_DESCRIPTION_DIR) + "/g1_23dof_rev_1_0.urdf", model::kAssumedG1Armature);
  return r;
}
Eigen::Matrix3d rot(const Eigen::VectorXd& q) { return Eigen::Quaterniond(q(6), q(3), q(4), q(5)).toRotationMatrix(); }

// Error-state difference y (-) x: Log(R_x^T R_y) and plain differences.
Ekf::Vector minus(const Ekf::Nominal& y, const Ekf::Nominal& x) {
  Ekf::Vector d;
  const Eigen::AngleAxisd a(Eigen::Matrix3d(x.R.transpose() * y.R));
  d.segment<3>(0) = a.angle() * a.axis();
  d.segment<3>(3) = y.v - x.v;
  d.segment<3>(6) = y.p - x.p;
  d.segment<3>(9) = y.d[0] - x.d[0];
  d.segment<3>(12) = y.d[1] - x.d[1];
  d.segment<3>(15) = y.bg - x.bg;
  d.segment<3>(18) = y.ba - x.ba;
  return d;
}

Ekf::Nominal randomNominal(std::mt19937& rng) {
  std::normal_distribution<double> n(0.0, 1.0);
  Ekf::Nominal x;
  x.R = Eigen::AngleAxisd(0.3, Eigen::Vector3d(n(rng), n(rng), n(rng)).normalized()).toRotationMatrix();
  x.v = 0.3 * Eigen::Vector3d(n(rng), n(rng), n(rng));
  x.p = Eigen::Vector3d(0.1, -0.05, 0.75);
  x.d[0] = Eigen::Vector3d(0.05, 0.1, 0.01);
  x.d[1] = Eigen::Vector3d(-0.02, -0.12, 0.0);
  x.bg = 0.01 * Eigen::Vector3d(n(rng), n(rng), n(rng));
  x.ba = 0.1 * Eigen::Vector3d(n(rng), n(rng), n(rng));
  return x;
}

}  // namespace

// Transition: column j of Phi against (propagate(x (+) eps e_j) (-) propagate(x)) / eps (central). With r_imu = 0 the only
// approximation is J_r(w dt) = I (error |w| dt^2 / 2 ~ 2e-6); with the G1's IMU offset the neglected dependence of the
// centripetal term on b_g adds at most |w| |r| dt per unit bias (checked separately, looser).
TEST(ErrorStateEkf, TransitionMatchesFiniteDifferencesOnTheManifold) {
  std::mt19937 rng(11);
  const double dt = 0.002, eps = 1e-6;
  for (int trial = 0; trial < 4; ++trial) {
    const Ekf::Nominal x = randomNominal(rng);
    const Eigen::Vector3d w_m(0.4, -0.7, 0.3), f_m(0.5, -0.3, 9.6);
    for (const Eigen::Vector3d& r : {Eigen::Vector3d::Zero().eval(), Eigen::Vector3d(0.04525, 0.0, -0.08339)}) {
      const Ekf::Matrix F = Ekf::transition(x, w_m, f_m, r, dt);
      const Ekf::Nominal y0 = Ekf::propagate(x, w_m, f_m, r, dt);
      double worst = 0.0, worst_bg = 0.0;
      for (int j = 0; j < Ekf::kNx; ++j) {
        Ekf::Vector e = Ekf::Vector::Zero();
        e(j) = eps;
        const Ekf::Vector col = (minus(Ekf::propagate(Ekf::retract(x, e), w_m, f_m, r, dt), y0) -
                                 minus(Ekf::propagate(Ekf::retract(x, -e), w_m, f_m, r, dt), y0)) / (2.0 * eps);
        const double err = (col - F.col(j)).lpNorm<Eigen::Infinity>();
        if (j >= 15 && j < 18) worst_bg = std::max(worst_bg, err);
        else worst = std::max(worst, err);
      }
      EXPECT_LE(worst, 1e-5) << "r_imu " << r.transpose();
      EXPECT_LE(worst_bg, r.norm() > 0 ? 2.0 * w_m.norm() * r.norm() * dt + 1e-5 : 1e-5) << "r_imu " << r.transpose();
    }
  }
}

// Measurements of a stance foot (position, rest velocity, height, flat sole): the 9 x 21 Jacobian is exact to first order.
TEST(ErrorStateEkf, FootMeasurementJacobianMatchesFiniteDifferences) {
  std::mt19937 rng(5);
  const double eps = 1e-6;
  for (int trial = 0; trial < 4; ++trial) {
    const Ekf::Nominal x = randomNominal(rng);
    const Eigen::Vector3d w_m(0.2, 0.5, -0.4), fk(0.03, 0.11, -0.72);
    const Eigen::Matrix3d Rfk = Eigen::AngleAxisd(0.2, Eigen::Vector3d(0.3, -1.0, 0.5).normalized()).toRotationMatrix();
    for (int i = 0; i < 2; ++i) {
      const auto H = Ekf::footJacobian(x, i, w_m, fk, Rfk);
      for (int j = 0; j < Ekf::kNx; ++j) {
        Ekf::Vector e = Ekf::Vector::Zero();
        e(j) = eps;
        const Ekf::FootVector col =
            (Ekf::footMeasurement(Ekf::retract(x, e), i, w_m, fk, Rfk) - Ekf::footMeasurement(Ekf::retract(x, -e), i, w_m, fk, Rfk)) / (2.0 * eps);
        EXPECT_LE((col - H.col(j)).lpNorm<Eigen::Infinity>(), 1e-8) << "foot " << i << " column " << j;
      }
    }
  }
}

namespace {
// Standing under the WBC on ground truth: 3.5 s, observations and ground truth recorded after 0.5 s.
struct Record {
  std::vector<common::RobotObservation> obs;
  std::vector<sim::GroundTruth> gt;
};
const Record& standing() {
  static const Record rec = [] {
    Record r;
    const std::string desc = HC_G1_DESCRIPTION_DIR;
    sim::Simulator sim(desc + "/g1_23dof_rev_1_0.xml", HC_G1_MESH_DIR, robot().model(), robot().limits().effort, sim::SimulatorOptions{});
    const common::Config sim_cfg = common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/simulation.conf");
    Eigen::VectorXd q0 = robot().standingConfiguration(sim_cfg.getDouble("standing.hip_pitch"), sim_cfg.getDouble("standing.knee"),
                                                       sim_cfg.getDouble("standing.shoulder_roll"));
    q0(2) += 0.001;
    sim.reset(q0, Eigen::VectorXd::Zero(29));
    controllers::WbcDemoController ctl(robot(), common::Config::fromFile(std::string(HC_G1_CONFIG_DIR) + "/wbc_weighted.conf"),
                                       controllers::Demo::Stand);
    common::RobotState st;
    st.source = common::RobotState::Source::GroundTruth;
    st.valid = true;
    auto g = sim.groundTruth();
    st.q = g.q;
    st.v = g.v;
    ctl.initialize(st);
    common::MotorCommand cmd;
    cmd.resize(23);
    for (int k = 0; k < 1750; ++k) {
      g = sim.groundTruth();
      st.q = g.q;
      st.v = g.v;
      if (k >= 250) {
        r.obs.push_back(sim.observe());
        r.gt.push_back(g);
      }
      ctl.update(0.002 * k, st, cmd);
      sim.setCommand(cmd);
      sim.advance(0.002);
    }
    return r;
  }();
  return rec;
}
template <class Estimator>
void start(Estimator& e, const Record& r) {
  e.reset(r.gt[0].q.head<3>(), rot(r.gt[0].q) * r.gt[0].v.head<3>(), r.obs[0]);
}
}  // namespace

// A constant gyro bias (0.004, -0.005, 0.003) rad/s added to 3 s of standing observations. The baseline KF copies the
// biased rate into its foot-at-rest velocity row, so its velocity estimate is biased by ~ |b x fk| and its position
// drifts (D-047). The EKF estimates the bias: its position error stays below a millimetre and its bias estimate converges.
TEST(ErrorStateEkf, EstimatesAGyroBiasThatMakesTheBaselineKfDrift) {
  const auto& r = standing();
  const Eigen::Vector3d b(0.004, -0.005, 0.003);
  estimation::KinematicKf kf(robot());
  Ekf ekf(robot());
  start(kf, r);
  common::RobotObservation o0 = r.obs[0];
  o0.imu.gyro += b;
  kf.reset(r.gt[0].q.head<3>(), rot(r.gt[0].q) * r.gt[0].v.head<3>(), o0);
  ekf.reset(r.gt[0].q.head<3>(), rot(r.gt[0].q) * r.gt[0].v.head<3>(), o0);
  double kf_err = 0.0, ekf_err = 0.0, ekf_tilt = 0.0;
  for (std::size_t k = 1; k < r.obs.size(); ++k) {
    common::RobotObservation o = r.obs[k];
    o.imu.gyro += b;
    kf.update(o, {1.0, 1.0});
    ekf.update(o, {1.0, 1.0});
    kf_err = (kf.state().q.head<2>() - r.gt[k].q.head<2>()).norm();
    ekf_err = (ekf.state().q.head<2>() - r.gt[k].q.head<2>()).norm();
    const Eigen::Vector3d ze = rot(ekf.state().q).col(2), zt = rot(r.gt[k].q).col(2);
    ekf_tilt = std::max(ekf_tilt, std::acos(std::clamp(ze.dot(zt), -1.0, 1.0)));
  }
  const Eigen::Vector3d be = ekf.gyroBias();
  std::printf("  [bias] after %.1f s: KF horizontal position error %.1f mm; EKF %.1f mm, bias estimate (%.5f, %.5f, %.5f) vs (%.5f, %.5f, "
              "%.5f) rad/s, max tilt error %.4f rad\n",
              0.002 * static_cast<double>(r.obs.size()), 1e3 * kf_err, 1e3 * ekf_err, be(0), be(1), be(2), b(0), b(1), b(2), ekf_tilt);
  EXPECT_GT(kf_err, 5e-3);           // ~3 mm/s over 3 s
  EXPECT_LT(ekf_err, 0.3 * kf_err);
  // Roll and pitch rate biases: through the flat-sole tilt reference and gravity (fast). The yaw-rate bias only through
  // the base yawing against the fixed feet in the kinematics (slower, D-048).
  EXPECT_LT((be.head<2>() - b.head<2>()).norm(), 2e-4);
  EXPECT_LT(std::abs(be(2) - b(2)), 0.5 * std::abs(b(2)));
  EXPECT_LT(ekf_tilt, 0.01);
  EXPECT_TRUE(ekf.state().valid);
  // The published angular velocity is bias-corrected.
  EXPECT_LT((ekf.state().v.segment<3>(3) - r.gt.back().v.segment<3>(3)).norm(), 2e-3);
}

// Robustness shared with the KF (D-040): invalid, repeated or out-of-order observations are not used and leave the
// estimate untouched; a gap invalidates it until reset; a confidence below min_confidence removes the foot's rows.
TEST(ErrorStateEkf, RejectsUnusableObservationsAsTheBaselineDoes) {
  const auto& r = standing();
  Ekf ekf(robot());
  start(ekf, r);
  for (std::size_t k = 1; k < 50; ++k) ekf.update(r.obs[k], {1.0, 1.0});
  const common::RobotState before = ekf.state();
  common::RobotObservation bad = r.obs[50];
  bad.imu.gyro(1) = std::numeric_limits<double>::infinity();
  ekf.update(bad, {1.0, 1.0});
  EXPECT_STREQ(ekf.status().rejected, "invalid observation");
  EXPECT_EQ(ekf.state().t_ns, before.t_ns);
  EXPECT_TRUE(ekf.state().q.isApprox(before.q, 0.0));
  ekf.update(r.obs[49], {1.0, 1.0});
  EXPECT_STREQ(ekf.status().rejected, "non-increasing time stamp");
  ekf.update(r.obs[50], {1.0, 1.0});
  EXPECT_STREQ(ekf.status().rejected, "");
  EXPECT_TRUE(ekf.state().valid);
  ekf.update(r.obs[80], {1.0, 1.0});  // 60 ms gap
  EXPECT_STREQ(ekf.status().rejected, "observation gap");
  EXPECT_FALSE(ekf.state().valid);
  ekf.update(r.obs[81], {1.0, 1.0});
  EXPECT_FALSE(ekf.state().valid);
  start(ekf, r);
  EXPECT_TRUE(ekf.state().valid);
  for (std::size_t k = 1; k < 30; ++k) ekf.update(r.obs[k], {1.0, 0.05});
  EXPECT_EQ(ekf.status().nis[1], 0.0);
  EXPECT_GT(ekf.status().nis[0], 0.0);
  EXPECT_EQ(ekf.linearization().rows, 9 + (ekf.settings().imu_yaw_noise > 0.0 ? 1 : 0));  // one foot + the IMU heading row
}

// D-055: numerical observability of the error state along the recorded standing data (MATHEMATICS §15). Local observability
// Gramian over 1 s, W = sum Psi_k^T H_k^T R_k^-1 H_k Psi_k with Psi_k = Reset_k Phi_k Psi_k-1 (the filter's own linearizations),
// scaled by prior standard deviations: an eigenvalue >= 1 means the second of data carries more information than the prior.
// With the flat-sole rows and the IMU heading row, only the horizontal translation (p_x, p_y with both feet) is
// unobservable; without the flat-sole rows the pitch tilt and the forward accelerometer bias become inseparable; without
// the heading row the yaw is unobservable.
namespace {
struct Spectrum {
  Ekf::Vector eig;
  Ekf::Matrix vec;
  int observable = 0;
};
Spectrum standingGramian(const estimation::EkfSettings& s) {
  const auto& r = standing();
  Ekf ekf(robot(), s);
  start(ekf, r);
  Ekf::Matrix psi = Ekf::Matrix::Identity(), W = Ekf::Matrix::Zero();
  for (std::size_t k = 1; k <= 500 && k < r.obs.size(); ++k) {
    ekf.update(r.obs[k], {1.0, 1.0});
    const auto& L = ekf.linearization();
    psi = (L.Reset * L.Phi * psi).eval();
    for (int i = 0; i < L.rows; ++i) {
      const Eigen::Matrix<double, 1, Ekf::kNx> hp = L.H.row(i) * psi;
      W.noalias() += hp.transpose() * hp / L.noise(i);
    }
  }
  Ekf::Vector scale;
  scale << 0.02, 0.02, 0.01, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.01, 0.01, 0.01, 0.1, 0.1, 0.1;
  const Eigen::SelfAdjointEigenSolver<Ekf::Matrix> es(scale.asDiagonal() * W * scale.asDiagonal());
  Spectrum sp{es.eigenvalues(), es.eigenvectors(), static_cast<int>((es.eigenvalues().array() >= 1.0).count())};
  return sp;
}
// Weight of an eigenvector on a set of error-state indices.
double weightOn(const Ekf::Matrix& vec, int col, std::initializer_list<int> idx) {
  double s = 0.0;
  for (int i : idx) s += vec(i, col) * vec(i, col);
  return std::sqrt(s);
}
}  // namespace

TEST(ErrorStateEkf, StandingObservabilityLeavesOnlyHorizontalTranslation) {
  const Spectrum def = standingGramian(estimation::EkfSettings{});
  EXPECT_EQ(def.observable, 19);
  for (int j = 0; j < 2; ++j)  // the two unobservable directions are horizontal translations of base and feet together
    EXPECT_GT(weightOn(def.vec, j, {6, 7, 9, 10, 12, 13}), 0.999) << "eigenvalue " << def.eig(j);
  EXPECT_GT(def.eig(2), 1.0);

  estimation::EkfSettings noflat;
  noflat.sole_flat_noise = 0.0;
  const Spectrum nf = standingGramian(noflat);
  EXPECT_EQ(nf.observable, 18);
  EXPECT_LT(nf.eig(2), 1e-2);
  EXPECT_GT(weightOn(nf.vec, 2, {1, 18}), 0.9);  // pitch tilt with the forward accelerometer bias

  estimation::EkfSettings noyaw;
  noyaw.imu_yaw_noise = 0.0;
  const Spectrum ny = standingGramian(noyaw);
  EXPECT_EQ(ny.observable, 18);
  EXPECT_LT(ny.eig(2), 1e-2);
  EXPECT_GT(weightOn(ny.vec, 2, {2}), 0.9);  // yaw
  std::printf("  [observability, 1 s standing] default %d/21 (3rd eigenvalue %.1f) | no flat-sole rows %d/21 (%.1e) | no heading row "
              "%d/21 (%.1e)\n", def.observable, def.eig(2), nf.observable, nf.eig(2), ny.observable, ny.eig(2));
}
