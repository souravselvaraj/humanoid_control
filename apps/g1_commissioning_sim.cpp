// g1_commissioning_sim: the commissioning sequence of docs/HARDWARE_COMMISSIONING.md in MuJoCo, lockstep, deterministic (D-075).
// SIMULATION ONLY: no SDK, no network. The same pure parts as the programs that may command the robot (humanoid_hw/posture.hpp,
// handover.hpp, the controller, the EKF, the supervisor); the plant hangs from a hoist (SimulatorOptions::rope, an assumption).
//   g1_commissioning_sim --deployment DIR --posture-config FILE [--config simulation.conf] [--set key=value ...] [--seed S]
//                        [--limp S] [--damping S] [--joint-tests J1,J2] [--ground-at T] [--no-handover] [--duration T]
//                        [--log PREFIX] [--print-hold-torques]
// Sequence (simulated time): from 0 the robot hangs limp (no command); from --limp, damping as in stage 2a (kd 1, knees 2);
// after --damping seconds of it, the joint tests (stage 2b: a pulse, then a step, on each joint named); then the posture stage
// (stage 3) from the measured posture. The hoist is lowered by its schedule (--set simulation.rope_lowering=...). GROUND is
// typed at --ground-at, or as soon after as the posture is settled: the controller and its EKF are initialized from the measured
// state and run in the shadow. HANDOVER is typed as soon as READY is shown (unless --no-handover). The controller then stands
// until --duration (supported standing, the hoist going on by its schedule).
// --print-hold-torques: the joint torques that hold the standing posture against gravity with the pelvis held and the feet free
// (Pinocchio, the controller's model), and the static error each posture gain would leave; then the end.
#include "estimator_config.hpp"
#include "humanoid_common/config.hpp"
#include "humanoid_common/motor_law.hpp"
#include "humanoid_controllers/control_loop.hpp"
#include "humanoid_controllers/mpc_wbc_controller.hpp"
#include "humanoid_hw/deployment.hpp"
#include "humanoid_hw/handover.hpp"
#include "humanoid_hw/posture.hpp"
#include "humanoid_hw/wire.hpp"
#include "humanoid_model/robot_model.hpp"
#include "humanoid_mujoco/simulator.hpp"
#include "safety_app.hpp"
#include "sim_config.hpp"
#include "start_conditions.hpp"

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/rnea.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace hc;

namespace {
enum class Stage { Limp, Damping, JointTests, Posture };
const char* stageName(Stage s) {
  switch (s) {
    case Stage::Limp: return "limp";
    case Stage::Damping: return "damping";
    case Stage::JointTests: return "joint_tests";
    case Stage::Posture: return "posture";
  }
  return "?";
}
double tiltOf(const Eigen::VectorXd& q) { return std::acos(std::clamp(1.0 - 2.0 * (q(3) * q(3) + q(4) * q(4)), -1.0, 1.0)); }  // quaternion (x, y, z, w)
double tiltWxyz(const Eigen::Vector4d& w) { return std::acos(std::clamp(1.0 - 2.0 * (w(1) * w(1) + w(2) * w(2)), -1.0, 1.0)); }
}  // namespace

int main(int argc, char** argv) try {
  std::string config = std::string(HC_G1_CONFIG_DIR) + "/simulation.conf", deployment_dir, posture_config, log_prefix, tests_arg;
  std::vector<std::string> overrides;
  double limp_s = 2.0, damping_s = 5.0, ground_at = -1.0, duration = 60.0, end_damping_at = -1.0;
  unsigned seed = 1;
  bool handover_auto = true, print_hold = false;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (++i >= argc) throw std::runtime_error(a + " needs a value");
      return argv[i];
    };
    if (a == "--deployment") deployment_dir = next();
    else if (a == "--posture-config") posture_config = next();
    else if (a == "--config") config = next();
    else if (a == "--set") overrides.push_back(next());
    else if (a == "--seed") seed = static_cast<unsigned>(std::stoul(next()));
    else if (a == "--limp") limp_s = std::stod(next());
    else if (a == "--damping") damping_s = std::stod(next());
    else if (a == "--joint-tests") tests_arg = next();
    else if (a == "--ground-at") ground_at = std::stod(next());
    else if (a == "--no-handover") handover_auto = false;
    else if (a == "--duration") duration = std::stod(next());
    else if (a == "--log") log_prefix = next();
    else if (a == "--print-hold-torques") print_hold = true;
    else if (a == "--end-damping-at") end_damping_at = std::stod(next());  // from then on the run's end: the certifier's damping
    else throw std::runtime_error("unknown option " + a);
  }
  if (deployment_dir.empty() || posture_config.empty()) throw std::runtime_error("--deployment DIR and --posture-config FILE are required");
  // The plant (simulation.conf and --set) and the controller (the frozen deployment) are configured separately, as on loopback.
  common::Config pcfg = common::Config::fromFile(config);
  for (const auto& o : overrides) {
    const auto eq = o.find('=');
    if (eq == std::string::npos) throw std::runtime_error("--set expects key=value");
    pcfg.set(o.substr(0, eq), o.substr(eq + 1));
  }
  pcfg.set("simulation.seed", std::to_string(seed));
  const common::Config rcfg0 = common::Config::fromFile(deployment_dir + "/robot.conf");
  const model::RobotModel robot(deployment_dir + "/" + rcfg0.getString("robot.urdf"), rcfg0.getDouble("robot.armature"));
  const auto& lim = robot.limits();
  const hw::Deployment deployment = hw::loadDeployment(deployment_dir, robot.jointNames(), lim.q_min, lim.q_max, lim.v_max, lim.effort);
  const common::Config& rcfg = deployment.robot;
  const common::Config& cfg = deployment.controller;
  const Eigen::VectorXd q_nominal = robot.standingConfiguration(rcfg.getDouble("standing.hip_pitch"), rcfg.getDouble("standing.knee"), rcfg.getDouble("standing.shoulder_roll"));
  const hw::PostureSettings posture_settings = [&] {
    hw::PostureSettings s = hw::loadPostureSettings(posture_config, robot.jointNames(), q_nominal.tail(robot.kNj));
    s.hold_s = duration + 10.0;  // the supported start ends the hold itself
    return s;
  }();

  if (print_hold) {
    // (1) feet free, pelvis held upright: the joint rows of g(q). (2) standing on both feet with the whole weight: the contact
    // wrenches of least norm that balance the base rows, g_b = J_b^T f (two 6D wrenches, world-aligned at the soles), and the joint
    // torques tau = g_j - J_j^T f. Static, the standing posture, the controller's model.
    pinocchio::Data d(robot.model());
    const Eigen::VectorXd g = pinocchio::computeGeneralizedGravity(robot.model(), d, q_nominal);
    pinocchio::computeJointJacobians(robot.model(), d, q_nominal);
    pinocchio::updateFramePlacements(robot.model(), d);
    Eigen::MatrixXd J(12, robot.model().nv), Jf(6, robot.model().nv);
    for (int i = 0; i < 2; ++i) {
      Jf.setZero();
      pinocchio::getFrameJacobian(robot.model(), d, robot.soleFrame(static_cast<model::Side>(i)), pinocchio::LOCAL_WORLD_ALIGNED, Jf);
      J.middleRows(6 * i, 6) = Jf;
    }
    const Eigen::MatrixXd JbT = J.leftCols(6).transpose();  // 6 x 12
    const Eigen::VectorXd f = JbT.completeOrthogonalDecomposition().solve(g.head(6));
    const Eigen::VectorXd tau_stand = g.tail(robot.kNj) - J.rightCols(robot.kNj).transpose() * f;
    std::printf("# standing: vertical forces %.1f and %.1f N (weight %.1f N)\n", f(2), f(8), g.head(6).norm() > 0 ? 9.81 * pinocchio::computeTotalMass(robot.model()) : 0.0);
    std::printf("joint,hold_torque_feet_free_Nm,standing_torque_Nm,kp,static_error_feet_free_rad,static_error_standing_rad,tau_max\n");
    for (Eigen::Index j = 0; j < robot.kNj; ++j) {
      const double kp = posture_settings.kp(j);
      std::printf("%s,%.3f,%.3f,%.1f,%.4f,%.4f,%.1f\n", robot.jointNames()[static_cast<std::size_t>(j)].c_str(), g(6 + j), tau_stand(j), kp, kp > 0.0 ? std::abs(g(6 + j)) / kp : INFINITY,
                  kp > 0.0 ? std::abs(tau_stand(j)) / kp : INFINITY, posture_settings.tau_max(j));
    }
    return 0;
  }

  // The plant: hanging from the hoist, 0.3 m above the floor, limp.
  const std::string desc = HC_G1_DESCRIPTION_DIR;
  const model::RobotModel plant_robot(desc + "/" + pcfg.getString("robot.urdf"), pcfg.getDouble("robot.armature"));
  sim::SimulatorOptions so = simulatorOptions(pcfg);
  if (!so.rope) throw std::runtime_error("the sequence needs the hoist: --set simulation.rope=true");
  sim::Simulator sim(desc + "/" + pcfg.getString("robot.mjcf"), HC_G1_MESH_DIR, plant_robot.model(), plant_robot.limits().effort, so);
  Eigen::VectorXd q0 = plant_robot.standingConfiguration(pcfg.getDouble("standing.hip_pitch"), pcfg.getDouble("standing.knee"), pcfg.getDouble("standing.shoulder_roll"));
  q0(2) += pcfg.getDouble("standing.clearance") + 0.3;
  sim.reset(q0, Eigen::VectorXd::Zero(plant_robot.model().nv));

  // The controller, as in g1_dds_control (lockstep MPC here), its EKF and supervisor; started only at GROUND.
  controllers::MpcWbcController ctl(robot, cfg, q_nominal);
  ctl.own_fallback = false;
  ctl.use_policy_references = cfg.getBool("mpc.use_policy_references", true);
  ctl.use_policy_feedforward = cfg.getBool("mpc.use_policy_feedforward", true);
  ctl.setGait(planning::GaitMode::Stand);
  estimation::ErrorStateEkf ekf(robot, ekfSettings(cfg));
  safety::SafetySupervisor supervisor(lim.effort, lim.q_min, lim.q_max, lim.v_max, safetySettings(cfg));
  controllers::ControlLoop<controllers::MpcWbcController> loop(ctl, &ekf, &supervisor, robot.model().nq, robot.model().nv, robot.kNj);
  apps::StartConditions start(robot, q_nominal);
  apps::FootLoadEstimate feet(robot, q_nominal);
  apps::EstimatorReadiness estimator_ready;
  double feet_share = 0.0;

  // The joint tests (stage 2b): a pulse, then a step, per joint named.
  std::vector<hw::JointTestSettings> tests;
  {
    std::stringstream ss(tests_arg);
    std::string name;
    while (std::getline(ss, name, ','))
      if (!name.empty())
        for (auto kind : {hw::JointTestSettings::Kind::Pulse, hw::JointTestSettings::Kind::Step}) tests.push_back(hw::loadJointTestSettings(posture_config, robot.jointNames(), name, kind));
  }
  common::MotorCommand damping, out, cmd_p, cmd_c, none;
  for (auto* c : {&damping, &out, &cmd_p, &cmd_c, &none}) c->resize(robot.kNj);
  for (Eigen::Index j = 0; j < robot.kNj; ++j) damping.kd(j) = robot.jointNames()[static_cast<std::size_t>(j)].find("knee") != std::string::npos ? 2.0 : 1.0;  // stage 2a's

  Stage stage = Stage::Limp;
  std::unique_ptr<hw::JointTestSession> test;
  std::size_t next_test = 0;
  std::unique_ptr<hw::PostureSession> posture;
  hw::HandoverSession handover;
  bool initialized = false, ground_typed = false, fell = false;
  double t_ground = -1.0, t_ready = -1.0, t_blend = -1.0, t_controller = -1.0, t_settled = -1.0, t_damping_start = -1.0, tension_at_blend = -1.0;
  double step_hold = 0.0, step_blend = 0.0, step_controller = 0.0, posture_error_hold = 0.0, worst_tilt_after = 0.0;
  const char* abort_reason = "";
  double t_end_damping = -1.0, z_before_end = 0.0, z_lowest_after = 1e9, tension_peak_after = 0.0, tilt_peak_after = 0.0;
  const double end_kd = static_cast<double>(deployment.certifier.damping_kd);
  Eigen::VectorXd tau(robot.kNj), tau_prev = Eigen::VectorXd::Zero(robot.kNj);
  bool have_tau = false;
  const double weight = 9.81 * pinocchio::computeTotalMass(plant_robot.model());
  std::FILE* csv = nullptr;
  if (!log_prefix.empty()) {
    csv = std::fopen((log_prefix + ".commissioning.csv").c_str(), "w");
    if (!csv) throw std::runtime_error("cannot write the log");
    std::fprintf(csv, "t,stage,handover,w,tension,fz_left,fz_right,base_z,tilt,tau_max,tau_step,posture_error,feet_share_est,feet_share_true,reason\n");
  }
  std::printf("# g1_commissioning_sim: deployment %s (id %.8s), seed %u, joint tests %zu, ground at %.1f s, duration %.1f s\n# plant: %s\n", deployment_dir.c_str(), deployment.id.c_str(), seed,
              tests.size(), ground_at, duration, sim.describe().c_str());
  for (long tick = 0; sim.time() < duration - 1e-9; ++tick) {
    const double t = sim.time();
    const common::RobotObservation& obs = sim.observe();
    const auto gt = sim.groundTruth();
    // What the operator does, and what is sent.
    if (stage == Stage::Limp && t >= limp_s) stage = Stage::Damping;
    if (stage == Stage::Damping && t >= limp_s + damping_s) stage = tests.empty() ? Stage::Posture : Stage::JointTests;
    const common::MotorCommand* send = &none;
    if (stage == Stage::Damping) send = &damping;
    if (stage == Stage::JointTests) {
      if (!test) test = std::make_unique<hw::JointTestSession>(tests[next_test], obs.joints.q);
      test->tick(t, true, 0.0, false, obs.joints, cmd_p);
      send = &cmd_p;
      if (test->phase() == hw::PosturePhase::Ended) {
        if (test->aborted()) {
          abort_reason = test->reason();
          std::printf("joint test %zu aborted: %s\n", next_test, test->reason());
          break;
        }
        test.reset();
        if (++next_test == tests.size()) stage = Stage::Posture;
      }
    }
    double w = 0.0;
    if (stage == Stage::Posture) {
      if (!posture) posture = std::make_unique<hw::PostureSession>(posture_settings, obs.joints.q);
      posture->tick(t, true, 0.0, false, obs.joints, cmd_p);
      feet_share = feet.update(cmd_p, obs.joints, 0.002);
      if (posture->settled() && t_settled < 0.0) t_settled = t;
      hw::HandoverInputs in;
      in.posture_settled = posture->settled();
      in.posture_fault = posture->aborted() || (posture->phase() == hw::PosturePhase::Ended && handover.phase() != hw::HandoverPhase::Controller);
      in.posture_ended = posture->phase() == hw::PosturePhase::Ended;
      in.start_ok = start.problem(obs, false) == nullptr;
      in.feet_loaded = feet_share >= 0.5 && feet_share <= 0.9;
      in.ground = !ground_typed && ground_at >= 0.0 && t >= ground_at;
      if (initialized) {  // the shadow: the controller computes every tick from here on
        common::RobotObservation oc = obs;
        oc.t_ns -= static_cast<std::int64_t>(std::llround(t_ground * 1e9));
        loop.tick(t - t_ground, t - t_ground, oc, nullptr, cmd_c);
        const auto& st = loop.state();
        in.estimator_ok = estimator_ready.update(st.q, st.v, obs.imu.quat_wxyz, 0.002);
        in.controller_ok = ctl.status().wbc_ok && ctl.status().policy_ok && std::string(ctl.status().phase) == "mpc" && supervisor.status().mode == safety::Mode::Nominal;
      }
      in.handover = handover_auto && handover.ready();
      const hw::HandoverPhase before = handover.phase();
      w = handover.tick(t, in);
      if (handover.initializeNow()) {  // GROUND accepted: the controller and its EKF from the measured state now
        ground_typed = true;
        t_ground = t;
        common::RobotState init;
        start.startState(obs, init);
        ctl.initialize(init);
        common::RobotObservation oc = obs;
        oc.t_ns = 0;
        ekf.reset(init.q.head<3>(), Eigen::Vector3d::Zero(), oc);
        initialized = true;
      }
      if (handover.phase() == hw::HandoverPhase::Ready && t_ready < 0.0) t_ready = t;
      if (handover.phase() == hw::HandoverPhase::Blend && before != hw::HandoverPhase::Blend) t_blend = t, tension_at_blend = gt.rope_tension;
      if (handover.phase() == hw::HandoverPhase::Controller && t_controller < 0.0) {
        t_controller = t;
        posture->end("handed over to the controller");
      }
      if (handover.phase() == hw::HandoverPhase::Damping && t_damping_start < 0.0) t_damping_start = t, abort_reason = posture->reason();
      if (handover.phase() == hw::HandoverPhase::Controller) send = &cmd_c;
      else if (handover.phase() == hw::HandoverPhase::Blend || handover.phase() == hw::HandoverPhase::Reverting) {
        common::blendCommands(cmd_p, cmd_c, w, out);
        send = &out;
      } else {
        send = &cmd_p;  // the posture stage's (its damping after a fault)
      }
      if (handover.phase() == hw::HandoverPhase::Ended) break;
    }
    // The torque the motors produce from what is sent (at the measured state), and its change per tick, by phase.
    common::motorTorque(*send, obs.joints.q, obs.joints.dq, lim.effort, tau);
    const double dstep = have_tau ? (tau - tau_prev).cwiseAbs().maxCoeff() : 0.0;
    tau_prev = tau;
    have_tau = true;
    const hw::HandoverPhase hp = handover.phase();
    if (stage == Stage::Posture && (hp == hw::HandoverPhase::Shadow || hp == hw::HandoverPhase::Ready)) step_hold = std::max(step_hold, dstep), posture_error_hold = std::max(posture_error_hold, posture->maxError());
    if (hp == hw::HandoverPhase::Blend || hp == hw::HandoverPhase::Reverting) step_blend = std::max(step_blend, dstep);
    if (hp == hw::HandoverPhase::Controller && t - t_controller < 2.0) step_controller = std::max(step_controller, dstep);
    if (t_controller >= 0.0) worst_tilt_after = std::max(worst_tilt_after, tiltOf(gt.q));
    if (t_ground >= 0.0 && (gt.q(2) < 0.45 || tiltOf(gt.q) > 0.6)) fell = true;
    if (csv && tick % 5 == 0)
      std::fprintf(csv, "%.3f,%s,%s,%.4f,%.1f,%.1f,%.1f,%.4f,%.4f,%.2f,%.3f,%.4f,%.3f,%.3f,%s\n", t, stageName(stage), hw::handoverName(hp), w, gt.rope_tension, gt.foot_wrench[0](2), gt.foot_wrench[1](2), gt.q(2),
                   tiltOf(gt.q), tau.cwiseAbs().maxCoeff(), dstep, posture ? posture->maxError() : 0.0, feet_share, (gt.foot_wrench[0](2) + gt.foot_wrench[1](2)) / weight, handover.reason());
    if (end_damping_at >= 0.0 && t >= end_damping_at) {  // the end of a run: damping as DdsRobotIO's last word (the deployment's kd), held
      for (Eigen::Index j = 0; j < robot.kNj; ++j) out.q_des(j) = obs.joints.q(j), out.dq_des(j) = 0.0, out.kp(j) = 0.0, out.tau_ff(j) = 0.0, out.kd(j) = end_kd;
      send = &out;
      if (t_end_damping < 0.0) t_end_damping = t, z_before_end = gt.q(2);
      z_lowest_after = std::min(z_lowest_after, gt.q(2));
      tension_peak_after = std::max(tension_peak_after, gt.rope_tension);
      tilt_peak_after = std::max(tilt_peak_after, tiltOf(gt.q));
    }
    sim.setCommand(*send);
    sim.advance(0.002);
  }
  if (csv) std::fclose(csv);
  const auto g = sim.groundTruth();
  const double fz = g.foot_wrench[0](2) + g.foot_wrench[1](2);
  const bool standing = t_controller >= 0.0 && !fell && tiltOf(g.q) < 0.1 && g.rope_tension < 0.05 * weight && fz > 0.9 * weight;
  std::printf("knee torques of the estimate: feet free %.2f / %.2f N m, standing %.2f / %.2f N m\n", feet.air(0), feet.air(1), feet.stand(0), feet.stand(1));
  std::printf("result: %s | posture settled %.2f s, ground %.2f s, ready %.2f s, blend %.2f s, controller %.2f s | hoist at the blend %.0f N (%.0f %% of the weight), at the end %.0f N; "
              "feet carry %.0f %% | final height %.3f m, tilt %.3f rad, largest tilt after the handover %.3f | torque change per tick, largest: hold %.2f, blend %.2f, controller's first 2 s %.2f N m | "
              "posture error in the hold up to %.3f rad | reverts %d%s%s\n",
              standing ? "STANDING" : fell ? "FELL" : t_controller >= 0.0 ? "NOT STANDING" : "NO HANDOVER", t_settled, t_ground, t_ready, t_blend, t_controller, tension_at_blend,
              100.0 * tension_at_blend / weight, g.rope_tension, 100.0 * fz / weight, g.q(2), tiltOf(g.q), worst_tilt_after, step_hold, step_blend, step_controller, posture_error_hold,
              handover.reverts(), *abort_reason ? " | aborted: " : "", abort_reason);
  if (t_end_damping >= 0.0)
    std::printf("end with damping (kd %.1f) at %.2f s: the base sank %.3f m (from %.3f to %.3f), the hoist's peak %.0f N (%.0f %% of the weight), largest tilt %.3f rad\n",
                end_kd, t_end_damping, z_before_end - z_lowest_after, z_before_end, z_lowest_after, tension_peak_after, 100.0 * tension_peak_after / weight, tilt_peak_after);
  printSafety(supervisor);
  return standing ? 0 : 1;
} catch (const std::exception& e) {
  std::fprintf(stderr, "%s: %s\n", argv[0], e.what());
  return 1;
}
