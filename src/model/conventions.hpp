// Quaternion ordering converters (PLAN.md §6.1). Pinocchio's configuration stores base quaternions as
// (x, y, z, w); MuJoCo qpos and the Unitree IMU use (w, x, y, z). Convert ONLY at I/O boundaries.
#pragma once

#include <Eigen/Core>

namespace hc::model {

inline Eigen::Vector4d xyzwFromWxyz(const Eigen::Vector4d& wxyz) { return {wxyz(1), wxyz(2), wxyz(3), wxyz(0)}; }
inline Eigen::Vector4d wxyzFromXyzw(const Eigen::Vector4d& xyzw) { return {xyzw(3), xyzw(0), xyzw(1), xyzw(2)}; }

}  // namespace hc::model
