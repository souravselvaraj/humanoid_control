// g1_estimator_replay: the controller's estimator on a raw recording of the physical robot (g1_hw_observe --raw), offline (D-071).
// The same receiver, the same 2 ms schedule of the host's clock and the same EKF settings as g1_dds_control; no DDS, no command.
//   g1_estimator_replay FILE.raw --deployment DIR [--assume hanging|still|standing] [--from S] [--until S] [--csv FILE]
// hanging: no foot in contact: IMU propagation and the heading measurement only. The base velocity is unobservable then.
// still:   only for a recording in which the whole robot rests: both soles are treated as points at rest in the world, which is
//          true for a robot that hangs still. Their height and flatness are not used (the robot stands on nothing). This shows how
//          the filter takes the real noise and biases. It does NOT validate the contact model: no recording with contact exists.
// standing: both feet flat on a level floor, the filter exactly as the controller uses it. For a recording of the robot standing under
//          its own controller. The legs then give a vertical that does not depend on the IMU, printed next to the IMU's two, to see
//          which of its frames is the pelvis's (D-071); as good as the encoders' zeros (2 mrad each make 4 to 5 mrad of tilt).
#include "estimator_config.hpp"
#include "humanoid_common/config.hpp"
#include "humanoid_hw/state_receiver.hpp"
#include "humanoid_hw/tick_pacer.hpp"
#include "humanoid_model/robot_model.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/multibody/data.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using namespace hc;

namespace {
struct FileCloser {
  void operator()(std::FILE* f) const { std::fclose(f); }
};
using File = std::unique_ptr<std::FILE, FileCloser>;
// Angles of the base's vertical (world z in base axes): forward tilt and roll (right side down positive).
Eigen::Vector2d tilt(const Eigen::Vector3d& up) { return {std::atan2(-up.x(), up.z()), std::atan2(up.y(), up.z())}; }
}  // namespace

int main(int argc, char** argv) try {
  std::string path, dir, assume = "hanging", csv;
  double from = 0.0, until = 1e9;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (++i >= argc) throw std::runtime_error(a + " needs a value");
      return argv[i];
    };
    if (a == "--deployment") dir = next();
    else if (a == "--assume") assume = next();
    else if (a == "--from") from = std::stod(next());
    else if (a == "--until") until = std::stod(next());
    else if (a == "--csv") csv = next();
    else if (path.empty() && a[0] != '-') path = a;
    else throw std::runtime_error("unknown option " + a);
  }
  if (path.empty() || dir.empty() || (assume != "hanging" && assume != "still" && assume != "standing")) throw std::runtime_error("FILE.raw --deployment DIR [--assume hanging|still|standing]");
  const common::Config rcfg = common::Config::fromFile(dir + "/robot.conf");
  common::Config cfg = common::Config::fromFile(dir + "/wbc.conf");
  cfg.merge(common::Config::fromFile(dir + "/mpc.conf"));
  const model::RobotModel robot(dir + "/" + rcfg.getString("robot.urdf"), rcfg.getDouble("robot.armature"));
  estimation::EkfSettings settings = ekfSettings(cfg);
  if (assume == "still") settings.sole_flat_noise = 0.0, settings.gate_chi2 = 24.32, settings.height_noise = 10.0;
  estimation::ErrorStateEkf ekf(robot, settings);
  hw::StateReceiver receiver(robot.jointNames(), robot.limits().q_min, robot.limits().q_max);

  File in(std::fopen(path.c_str(), "rb"));
  char magic[8];
  if (!in || std::fread(magic, 1, 8, in.get()) != 8 || std::memcmp(magic, "HCLOWST1", 8) != 0) throw std::runtime_error("not a raw recording: " + path);
  File out(csv.empty() ? nullptr : std::fopen(csv.c_str(), "w"));
  if (out) std::fprintf(out.get(), "t,age_ms,tilt_fwd,roll,imu_tilt_fwd,imu_roll,yaw,imu_yaw,bgx,bgy,bgz,bax,bay,baz,vx,vy,vz,vstd,nis_l,nis_r,valid\n");

  std::int64_t t_message = 0;
  hw::LowStateImage m;
  common::RobotObservation received, obs;  // the newest usable state; the one a tick takes
  received.joints.resize(robot.kNj);
  auto readMessage = [&] { return std::fread(&t_message, sizeof t_message, 1, in.get()) == 1 && std::fread(&m, sizeof m, 1, in.get()) == 1; };
  hw::TickPacerSettings own;
  own.follow_arrivals = false;
  hw::TickPacer pacer(own);
  if (!readMessage()) throw std::runtime_error("empty recording");
  const std::int64_t t0 = t_message;
  while (1e-9 * static_cast<double>(t_message - t0) < from || (receiver.receive(m, t_message, received) & hw::kStateRejects))
    if (!readMessage()) throw std::runtime_error("no usable state");
  pacer.start(received.t_ns);
  Eigen::Vector3d p0 = Eigen::Vector3d::Zero();  // as in g1_dds_control: orientation from the IMU, height from the soles on z = 0
  {
    pinocchio::Data d(robot.model());
    Eigen::VectorXd q = pinocchio::neutral(robot.model());
    const auto& w = received.imu.quat_wxyz;
    q.segment<4>(3) << w(1), w(2), w(3), w(0);  // Pinocchio (x, y, z, w)
    q.tail(robot.kNj) = received.joints.q;
    pinocchio::framesForwardKinematics(robot.model(), d, q);
    p0.z() = -0.5 * (d.oMf[robot.soleFrame(model::Side::Left)].translation().z() + d.oMf[robot.soleFrame(model::Side::Right)].translation().z());
  }
  ekf.reset(p0, Eigen::Vector3d::Zero(), received);
  const double confidence = assume == "hanging" ? 0.0 : 1.0;
  pinocchio::Data data(robot.model());  // the vertical from the legs alone: the normal of the soles in base axes
  Eigen::VectorXd q_fk = pinocchio::neutral(robot.model());
  Eigen::Vector3d legs = Eigen::Vector3d::Zero(), imu_up = Eigen::Vector3d::Zero(), acc_up = Eigen::Vector3d::Zero(), filter_up = Eigen::Vector3d::Zero();
  long ticks = 0, repeated = 0, invalid = 0;
  double max_age = 0.0, max_dt = 0.0, t_invalid = -1.0, sum_nis = 0.0;
  std::int64_t last_used = received.t_ns;
  bool more = readMessage();
  Eigen::Vector2d first_difference = Eigen::Vector2d::Zero(), last_difference = Eigen::Vector2d::Zero();
  while (more) {
    // The tick starts as in g1_dds_control (TickPacer::startTime): every message up to the start is received first.
    while (more && t_message <= pacer.notBefore()) {
      receiver.receive(m, t_message, received);  // writes `received` only if the message is usable
      more = readMessage();
    }
    while (more && received.t_ns < pacer.acceptFrom() && t_message <= pacer.waitUntil()) {  // no unused state yet: the next ones
      receiver.receive(m, t_message, received);
      more = readMessage();
    }
    const std::int64_t now = pacer.startTime(received.t_ns >= pacer.acceptFrom() ? received.t_ns : pacer.waitUntil() + 1);
    if (!more || 1e-9 * static_cast<double>(now - t0) > until) break;
    const bool fresh = received.t_ns > last_used;
    const auto tick = pacer.begin(now, received.t_ns, fresh);
    ++ticks;
    max_age = std::max(max_age, 1e-6 * static_cast<double>(now - received.t_ns));
    if (!fresh) {
      ++repeated;
      continue;
    }
    max_dt = std::max(max_dt, 1e-6 * static_cast<double>(received.t_ns - last_used));
    last_used = received.t_ns;
    obs = received;
    ekf.update(obs, {confidence, confidence});
    const auto& s = ekf.status();
    sum_nis += 0.5 * (s.nis[0] + s.nis[1]);
    if (!s.valid) {
      ++invalid;
      if (t_invalid < 0.0) t_invalid = tick.t;
    }
    const auto& q = obs.imu.quat_wxyz;
    const Eigen::Matrix3d Ri = Eigen::Quaterniond(q(0), q(1), q(2), q(3)).toRotationMatrix();
    const Eigen::Matrix3d& R = ekf.rotation();
    const Eigen::Vector2d a = tilt(R.row(2)), b = tilt(Ri.row(2));
    if (assume == "standing") {
      q_fk.tail(robot.kNj) = obs.joints.q;
      pinocchio::framesForwardKinematics(robot.model(), data, q_fk);
      for (auto side : {model::Side::Left, model::Side::Right}) legs += 0.5 * data.oMf[robot.soleFrame(side)].rotation().col(2);
      imu_up += Ri.row(2).transpose();
      acc_up += obs.imu.accel;  // at rest on average
      filter_up += R.row(2).transpose();
    }
    last_difference = a - b;
    if (ticks == 1) first_difference = last_difference;
    const double yaw = std::atan2(R(1, 0), R(0, 0)), imu_yaw = std::atan2(Ri(1, 0), Ri(0, 0));
    if (out && ticks % 5 == 0)
      std::fprintf(out.get(), "%.4f,%.3f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.3f,%.3f,%d\n", tick.t, 1e-6 * static_cast<double>(now - obs.t_ns), a(0), a(1), b(0), b(1), yaw,
                   imu_yaw, ekf.gyroBias()(0), ekf.gyroBias()(1), ekf.gyroBias()(2), ekf.accelBias()(0), ekf.accelBias()(1), ekf.accelBias()(2), ekf.velocity()(0), ekf.velocity()(1), ekf.velocity()(2),
                   std::sqrt(ekf.covariance().diagonal().segment<3>(3).maxCoeff()), s.nis[0], s.nis[1], s.valid);
  }
  const auto& s = ekf.status();
  const Eigen::Vector3d bg = ekf.gyroBias(), ba = ekf.accelBias(), v = ekf.velocity();
  std::printf("%s, %s: %ld messages, %ld usable, %ld ticks of 2 ms, %ld without a new state; state age at most %.2f ms, longest step of the filter %.2f ms\n", path.c_str(), assume.c_str(), receiver.timing().received,
              receiver.timing().used, ticks, repeated, max_age, max_dt);
  std::printf("  accepted %ld, rejected %ld (%s), gated feet %ld + %ld, decomposition failures %ld, mean NIS per foot %.2f (7 rows), largest %.1f | not valid in %ld ticks%s\n", s.accepted, s.rejected_count, s.rejected,
              s.gated[0], s.gated[1], s.decomposition_failures, sum_nis / std::max(1.0, static_cast<double>(s.accepted)), s.max_nis, invalid,
              t_invalid >= 0.0 ? (", first at " + std::to_string(t_invalid) + " s (velocity uncertainty)").c_str() : "");
  std::printf("  tilt minus the IMU quaternion's [mrad] forward, roll: first %.1f, %.1f; last %.1f, %.1f | gyro bias [mrad/s] %.2f %.2f %.2f | accelerometer bias [m/s^2] %.3f %.3f %.3f | velocity [mm/s] %.1f %.1f %.1f\n",
              1e3 * first_difference(0), 1e3 * first_difference(1), 1e3 * last_difference(0), 1e3 * last_difference(1), 1e3 * bg(0), 1e3 * bg(1), 1e3 * bg(2), ba(0), ba(1), ba(2), 1e3 * v(0), 1e3 * v(1), 1e3 * v(2));
  if (assume == "standing") {
    const Eigen::Vector2d l = tilt(legs), i = tilt(imu_up), a = tilt(acc_up), e = tilt(filter_up);
    std::printf("  mean tilt [mrad] forward, roll: from the legs on a level floor %.1f, %.1f | minus it: IMU quaternion %+.1f, %+.1f, accelerometer %+.1f, %+.1f, estimator %+.1f, %+.1f\n", 1e3 * l(0), 1e3 * l(1),
                1e3 * (i - l)(0), 1e3 * (i - l)(1), 1e3 * (a - l)(0), 1e3 * (a - l)(1), 1e3 * (e - l)(0), 1e3 * (e - l)(1));
  }
  return 0;
} catch (const std::exception& e) {
  std::fprintf(stderr, "%s: %s\n", argv[0], e.what());
  return 1;
}
