// humanoid_common: configuration files (D-026) and the motor law.
#include "humanoid_common/config.hpp"
#include "humanoid_common/motor_law.hpp"

#include <gtest/gtest.h>

using hc::common::Config;

TEST(Config, ParsesSectionsTypesAndComments) {
  const Config c = Config::fromString(R"(
# comment
top = 3
[sim]
dt = 0.001        ; trailing comment
name = euler fast
on = true
gains = 1 2.5 -3e-2
)");
  EXPECT_EQ(c.getInt("top"), 3);
  EXPECT_DOUBLE_EQ(c.getDouble("sim.dt"), 0.001);
  EXPECT_EQ(c.getString("sim.name"), "euler fast");
  EXPECT_TRUE(c.getBool("sim.on"));
  const Eigen::VectorXd g = c.getVector("sim.gains");
  ASSERT_EQ(g.size(), 3);
  EXPECT_DOUBLE_EQ(g(2), -3e-2);
  EXPECT_DOUBLE_EQ(c.getDouble("sim.missing", 7.0), 7.0);
}

TEST(Config, FailsLoudlyOnMissingKeysBadValuesAndBadSyntax) {
  const Config c = Config::fromString("[a]\nx = 1.5abc\ny = maybe\n");
  EXPECT_THROW(c.getDouble("a.nope"), std::runtime_error);
  EXPECT_THROW(c.getDouble("a.x"), std::runtime_error);
  EXPECT_THROW(c.getBool("a.y"), std::runtime_error);
  EXPECT_THROW(Config::fromString("[a\nx = 1\n"), std::runtime_error);
  EXPECT_THROW(Config::fromString("just text\n"), std::runtime_error);
  EXPECT_THROW(Config::fromFile("/nonexistent/file.conf"), std::runtime_error);
}

TEST(Config, ReportsUnusedKeys) {
  const Config c = Config::fromString("[a]\nused = 1\ntypo = 2\n");
  c.getDouble("a.used");
  const auto u = c.unusedKeys();
  ASSERT_EQ(u.size(), 1u);
  EXPECT_EQ(u[0], "a.typo");
}

TEST(MotorLaw, IsTheUnitreeLawClampedToTheEffortLimit) {
  hc::common::MotorCommand c;
  c.resize(2);
  c.q_des << 1.0, 0.0;
  c.dq_des << 0.0, 0.0;
  c.kp << 10.0, 10.0;
  c.kd << 1.0, 1.0;
  c.tau_ff << 0.5, -100.0;
  Eigen::VectorXd q(2), dq(2), effort(2), tau;
  q << 0.8, 0.0;
  dq << 0.3, 0.0;
  effort << 50.0, 20.0;
  hc::common::motorTorque(c, q, dq, effort, tau);
  EXPECT_DOUBLE_EQ(tau(0), 0.5 + 10.0 * 0.2 - 0.3);
  EXPECT_DOUBLE_EQ(tau(1), -20.0);
}
