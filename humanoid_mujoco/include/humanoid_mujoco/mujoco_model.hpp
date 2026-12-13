// MuJoCo model loading for the simulated plant (simulation only: control libraries never link MuJoCo).
// The committed MJCF is byte-identical to upstream and refers to meshes relative to itself; the meshes
// are fetched by CMake (not committed), so the mesh directory is set on the parsed spec at load time.
#pragma once

#include <mujoco/mujoco.h>

#include <memory>
#include <string>

namespace hc::sim {

struct MjModelDeleter {
  void operator()(mjModel* m) const { mj_deleteModel(m); }
};
struct MjDataDeleter {
  void operator()(mjData* d) const { mj_deleteData(d); }
};
using MjModelPtr = std::unique_ptr<mjModel, MjModelDeleter>;
using MjDataPtr = std::unique_ptr<mjData, MjDataDeleter>;

// Parses `mjcf_path`, points the compiler's mesh directory at `mesh_dir` and compiles.
// Throws std::runtime_error with MuJoCo's message on failure.
MjModelPtr loadModel(const std::string& mjcf_path, const std::string& mesh_dir);

}  // namespace hc::sim
