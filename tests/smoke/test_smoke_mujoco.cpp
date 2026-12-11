// M0 smoke test: MuJoCo 3.17 (official prebuilt) loads the G1 23-DoF rev_1_0 MJCF, with meshes from
// the pinned unitree_rl_gym archive (fetched by CMake, not committed), and steps it.
//
// The MJCF has 47 mesh geoms: 27 are visual-only (contype = conaffinity = 0, density = 0) and 20 are
// collision geoms (default contype/conaffinity) used for self-collision and knee/hand/torso contact.
// The meshes are therefore required for a faithful plant; this test pins those counts so that a
// model change cannot silently alter the collision model.
#include <gtest/gtest.h>

#include <mujoco/mujoco.h>

#include <array>
#include <cmath>
#include <memory>
#include <string>

namespace {

const std::string kMjcf = std::string(HC_ROBOTS_DIR) + "/g1_23dof/g1_23dof_rev_1_0.xml";

struct SpecDeleter { void operator()(mjSpec* s) const { mj_deleteSpec(s); } };
struct ModelDeleter { void operator()(mjModel* m) const { mj_deleteModel(m); } };
struct DataDeleter { void operator()(mjData* d) const { mj_deleteData(d); } };
using SpecPtr = std::unique_ptr<mjSpec, SpecDeleter>;
using ModelPtr = std::unique_ptr<mjModel, ModelDeleter>;
using DataPtr = std::unique_ptr<mjData, DataDeleter>;

ModelPtr loadG1() {
  std::array<char, 1024> err{};
  SpecPtr spec(mj_parseXML(kMjcf.c_str(), nullptr, err.data(), static_cast<int>(err.size())));
  if (!spec) {
    ADD_FAILURE() << "mj_parseXML failed: " << err.data();
    return nullptr;
  }
  // The committed MJCF uses meshdir="meshes" relative to itself; point it at the pinned archive.
  mjs_setString(spec->compiler.meshdir, HC_G1_MESH_DIR);
  ModelPtr model(mj_compile(spec.get(), nullptr));
  if (!model) ADD_FAILURE() << "mj_compile failed: " << mjs_getError(spec.get());
  return model;
}

}  // namespace

TEST(SmokeMujoco, LoadsG1WithExpectedDimensions) {
  const ModelPtr m = loadG1();
  ASSERT_TRUE(m);
  // Free joint: qpos has 7 entries (p, quaternion wxyz), qvel has 6.
  EXPECT_EQ(m->nq, 30);
  EXPECT_EQ(m->nv, 29);
  EXPECT_EQ(m->nu, 23);
  EXPECT_EQ(m->njnt, 24);  // free joint + 23 hinges
  EXPECT_EQ(m->jnt_type[0], mjJNT_FREE);

  int mesh_geoms = 0, collision_mesh_geoms = 0;
  for (int g = 0; g < m->ngeom; ++g) {
    if (m->geom_type[g] != mjGEOM_MESH) continue;
    ++mesh_geoms;
    if (m->geom_contype[g] != 0 || m->geom_conaffinity[g] != 0) ++collision_mesh_geoms;
  }
  EXPECT_EQ(mesh_geoms, 47);
  EXPECT_EQ(collision_mesh_geoms, 20);
}

TEST(SmokeMujoco, StepsWithoutNonFiniteState) {
  const ModelPtr m = loadG1();
  ASSERT_TRUE(m);
  DataPtr d(mj_makeData(m.get()));
  ASSERT_TRUE(d);
  mj_resetData(m.get(), d.get());
  // Zero torque: the robot falls under gravity; only numerical sanity is checked here.
  for (int i = 0; i < 500; ++i) mj_step(m.get(), d.get());
  for (int i = 0; i < m->nq; ++i) EXPECT_TRUE(std::isfinite(d->qpos[i])) << "qpos[" << i << "]";
  for (int i = 0; i < m->nv; ++i) EXPECT_TRUE(std::isfinite(d->qvel[i])) << "qvel[" << i << "]";
  EXPECT_NEAR(d->time, 500 * m->opt.timestep, 1e-12);
}
