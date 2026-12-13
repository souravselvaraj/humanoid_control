#include "humanoid_mujoco/mujoco_model.hpp"

#include <array>
#include <stdexcept>

namespace hc::sim {

namespace {
struct SpecDeleter {
  void operator()(mjSpec* s) const { mj_deleteSpec(s); }
};
}  // namespace

MjModelPtr loadModel(const std::string& mjcf_path, const std::string& mesh_dir) {
  std::array<char, 1024> err{};
  std::unique_ptr<mjSpec, SpecDeleter> spec(mj_parseXML(mjcf_path.c_str(), nullptr, err.data(), static_cast<int>(err.size())));
  if (!spec) throw std::runtime_error("loadModel: mj_parseXML(" + mjcf_path + ") failed: " + err.data());
  mjs_setString(spec->compiler.meshdir, mesh_dir.c_str());
  MjModelPtr model(mj_compile(spec.get(), nullptr));
  if (!model) throw std::runtime_error("loadModel: mj_compile failed: " + std::string(mjs_getError(spec.get())));
  return model;
}

}  // namespace hc::sim
