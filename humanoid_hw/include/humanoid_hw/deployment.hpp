// A frozen deployment configuration (M12): a directory that holds everything a controller run depends on, with a manifest of
// SHA-256 checksums. Loading it fails if a file differs from the manifest, is missing, or is not listed. A program that runs
// from a deployment accepts no overrides.
//
// MANIFEST.sha256 has the format of `sha256sum` ("<64 hex digits>  <path relative to the directory>"); the robot model is
// listed too, by its relative path. The deployment's identity is the checksum of the manifest itself.
#pragma once

#include "humanoid_common/config.hpp"
#include "humanoid_hw/command_certifier.hpp"

#include <Eigen/Core>

#include <string>
#include <vector>

namespace hc::hw {

std::string sha256(const std::string& bytes);      // lower-case hex (FIPS 180-4)
std::string sha256File(const std::string& path);   // throws if unreadable

struct Deployment {
  std::string directory, id;            // id: sha256 of the manifest
  common::Config robot, controller;     // robot.conf; wbc.conf overlaid with mpc.conf
  CertifierSettings certifier;          // certifier.conf
};
// joints, effort, v_max: the model's, in its joint order. Every joint needs its own torque limit, and no limit may exceed the
// model's.
Deployment loadDeployment(const std::string& directory, const std::vector<std::string>& joints, const Eigen::VectorXd& q_min, const Eigen::VectorXd& q_max,
                          const Eigen::VectorXd& v_max, const Eigen::VectorXd& effort);
// The [certifier] section alone.
CertifierSettings certifierSettings(const common::Config& c, const std::vector<std::string>& joints, const Eigen::VectorXd& q_min, const Eigen::VectorXd& q_max,
                                    const Eigen::VectorXd& v_max, const Eigen::VectorXd& effort);

}  // namespace hc::hw
