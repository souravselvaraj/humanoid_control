// g1_sim: launch the G1 in MuJoCo headless (no ROS, no Python).
//   g1_sim [--config FILE] [--controller pd] [--duration S] [--log FILE] [--log-every N]
//          [--push T0 DURATION FX FY FZ]   (force on the pelvis CoM, world axes, N)
// Prints the plant configuration, the run summary and the real-time factor. The replay log (--log) can be
// rendered with tools/replay.py.
#include "humanoid_common/config.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mujoco/simulator.hpp"

#include <Eigen/Geometry>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

using namespace hc;

namespace {

sim::SimulatorOptions simulatorOptions(const common::Config& c) {
  sim::SimulatorOptions o;
  o.timestep = c.getDouble("simulation.timestep");
  const std::string integ = c.getString("simulation.integrator");
  o.integrator = integ == "euler" ? mjINT_EULER : integ == "implicitfast" ? mjINT_IMPLICITFAST : integ == "implicit" ? mjINT_IMPLICIT : -1;
  if (o.integrator < 0) throw std::runtime_error("simulation.integrator must be euler, implicitfast or implicit");
  o.friction = c.getDouble("simulation.friction");
  o.joint_damping = c.getDouble("simulation.joint_damping");
  o.armature = c.getDouble("simulation.plant_armature");
  o.command_delay = c.getDouble("simulation.command_delay");
  o.observation_delay = c.getDouble("simulation.observation_delay");
  o.noise_q = c.getDouble("simulation.noise_q");
  o.noise_dq = c.getDouble("simulation.noise_dq");
  o.noise_gyro = c.getDouble("simulation.noise_gyro");
  o.noise_accel = c.getDouble("simulation.noise_accel");
  o.noise_orientation = c.getDouble("simulation.noise_orientation");
  o.seed = static_cast<uint64_t>(c.getDouble("simulation.seed"));
  return o;
}

}  // namespace

int main(int argc, char** argv) {
  std::string config_path = std::string(HC_G1_CONFIG_DIR) + "/simulation.conf", controller = "pd", log_path;
  double duration = 5.0;
  int log_every = 10;
  double push[5] = {-1, 0, 0, 0, 0};
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) throw std::runtime_error("missing value after " + a);
      return argv[++i];
    };
    if (a == "--config") config_path = next();
    else if (a == "--controller") controller = next();
    else if (a == "--duration") duration = std::stod(next());
    else if (a == "--log") log_path = next();
    else if (a == "--log-every") log_every = std::stoi(next());
    else if (a == "--push") for (double& p : push) p = std::stod(next());
    else {
      std::fprintf(stderr, "usage: g1_sim [--config FILE] [--controller pd] [--duration S] [--log FILE] [--log-every N] "
                           "[--push T0 DURATION FX FY FZ]\n");
      return 2;
    }
  }
  const common::Config cfg = common::Config::fromFile(config_path);
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  const model::RobotModel robot(desc + "/" + cfg.getString("robot.urdf"), cfg.getDouble("robot.armature"));
  sim::Simulator simulator(desc + "/" + cfg.getString("robot.mjcf"), HC_G1_MESH_DIR, robot.model(), robot.limits().effort,
                           simulatorOptions(cfg));
  Eigen::VectorXd q0 = robot.standingConfiguration(cfg.getDouble("standing.hip_pitch"), cfg.getDouble("standing.knee"));
  q0(2) += cfg.getDouble("standing.clearance");
  simulator.reset(q0, Eigen::VectorXd::Zero(robot.model().nv));
  if (!log_path.empty()) simulator.openLog(log_path, log_every);
  if (controller != "pd") throw std::runtime_error("unknown controller " + controller + " (available: pd)");
  common::MotorCommand cmd;
  cmd.resize(robot.kNj);
  cmd.q_des = q0.tail(robot.kNj);
  cmd.kp.setConstant(cfg.getDouble("pd.kp"));
  cmd.kd.setConstant(cfg.getDouble("pd.kd"));
  for (const auto& k : cfg.unusedKeys()) std::fprintf(stderr, "warning: unused config key %s\n", k.c_str());
  std::printf("# g1_sim: config %s, controller %s, duration %.2f s\n# plant: %s\n", config_path.c_str(), controller.c_str(), duration,
              simulator.describe().c_str());

  const double control_dt = 0.002;  // 500 Hz command rate
  const auto t0 = std::chrono::steady_clock::now();
  bool fell = false;
  for (double t = 0.0; t < duration - 1e-9; t += control_dt) {
    const bool pushing = push[0] >= 0 && t >= push[0] && t < push[0] + push[1];
    Eigen::Matrix<double, 6, 1> w = Eigen::Matrix<double, 6, 1>::Zero();
    if (pushing) w.head<3>() << push[2], push[3], push[4];
    simulator.setExternalWrench("pelvis", w);
    simulator.setCommand(cmd);
    simulator.advance(control_dt);
    const auto g = simulator.groundTruth();
    if (g.q(2) < 0.4) {
      fell = true;
      std::printf("FALL detected at t = %.3f s (base height %.3f m)\n", g.t, g.q(2));
      break;
    }
  }
  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  simulator.closeLog();
  const auto g = simulator.groundTruth();
  const Eigen::Quaterniond qb(g.q(6), g.q(3), g.q(4), g.q(5));
  const double tilt = std::acos(std::min(1.0, (qb.toRotationMatrix() * Eigen::Vector3d::UnitZ()).z()));
  std::printf("t %.3f s | base (%.4f, %.4f, %.4f) m, tilt %.4f rad | foot normal forces %.1f + %.1f N (m g %.1f N) | %s\n", g.t,
              g.q(0), g.q(1), g.q(2), tilt, g.foot_wrench[0](2), g.foot_wrench[1](2), robot.mass() * 9.81, fell ? "FELL" : "standing");
  std::printf("wall %.3f s, real-time factor %.1fx (%lld physics steps)\n", wall, g.t / wall, static_cast<long long>(simulator.steps()));
  return fell ? 1 : 0;
}
