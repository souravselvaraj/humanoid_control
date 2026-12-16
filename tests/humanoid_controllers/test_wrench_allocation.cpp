// Distribution of the WBC feedback's force and moment over the stance feet (D-069).
#include "humanoid_controllers/wrench_allocation.hpp"

#include <gtest/gtest.h>

#include <random>

using namespace hc::controllers;
using Eigen::Vector3d;

namespace {
Wrench total(const std::array<Wrench, 2>& d, const std::array<Vector3d, 2>& p, const Vector3d& c) {
  Wrench w = Wrench::Zero();
  for (std::size_t i = 0; i < 2; ++i) {
    w.head<3>() += d[i].head<3>();
    w.tail<3>() += (p[i] - c).cross(Vector3d(d[i].head<3>())) + d[i].tail<3>();
  }
  return w;
}
}  // namespace

TEST(WrenchAllocation, GivesTheTotalWithTheSmallestWrenches) {
  std::mt19937 rng(2);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  const std::array<Vector3d, 2> p{Vector3d(0.05, 0.12, 0.0), Vector3d(-0.1, -0.11, 0.01)};
  const Vector3d c(0.0, 0.01, 0.65);
  const double lever = 0.05;
  for (int t = 0; t < 200; ++t) {
    const Vector3d force(50 * u(rng), 50 * u(rng), 80 * u(rng)), moment(20 * u(rng), 20 * u(rng), 5 * u(rng));
    Wrench want;
    want << force, moment;
    std::array<Wrench, 2> d;
    for (const std::array<double, 2> share : {std::array<double, 2>{150.0, 160.0}, {300.0, 10.0}, {315.0, 0.0}}) {
      ASSERT_TRUE(distributeWrench(force, moment, c, p, share, lever, d));
      EXPECT_LE((total(d, p, c) - want).norm(), 1e-9 * want.norm());
      if (share[1] == 0.0) {
        EXPECT_EQ(d[1].norm(), 0.0);
        continue;
      }
      // Smallest: no change that keeps the total makes the weighted norm smaller (it is orthogonal to the null space).
      const Vector3d df(u(rng), u(rng), u(rng)), dm(0.1 * u(rng), 0.1 * u(rng), 0.1 * u(rng));
      std::array<Wrench, 2> n;
      n[0] << df, dm;
      n[1] << -df, -dm - (p[0] - p[1]).cross(df);
      ASSERT_LE(total(n, p, c).norm(), 1e-12);
      double inner = 0.0, size = 0.0;
      for (std::size_t i = 0; i < 2; ++i) {
        inner += (d[i].head<3>().dot(n[i].head<3>()) + d[i].tail<3>().dot(n[i].tail<3>()) / (lever * lever)) / share[i];
        size += (d[i].head<3>().norm() * n[i].head<3>().norm() + d[i].tail<3>().norm() * n[i].tail<3>().norm() / (lever * lever)) / share[i];
      }
      EXPECT_LE(std::abs(inner), 1e-9 * size);
    }
  }
  std::array<Wrench, 2> d;
  EXPECT_FALSE(distributeWrench(Vector3d::Ones(), Vector3d::Ones(), c, p, {0.0, 0.0}, lever, d));
}
