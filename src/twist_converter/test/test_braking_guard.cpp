#include <gtest/gtest.h>
#include "twist_converter/braking_guard.hpp"
using braking_guard::commandScale;
using braking_guard::Config;
using braking_guard::Point;

TEST(BrakingGuard, FasterMotionNeedsMoreRoom)
{
  Config c;
  // Distance from body to obstacle = margin + reaction + braking.
  EXPECT_NEAR(c.margin + braking_guard::stoppingDistance(0.1, c), 0.1225, 1e-9);
  EXPECT_NEAR(c.margin + braking_guard::stoppingDistance(0.3, c), 0.2825, 1e-9);
  std::vector<Point> points{{0.50, 0.0}};
  EXPECT_DOUBLE_EQ(commandScale(points, 0.1, 0, 0, 0, c), 1.0);
  EXPECT_GT(commandScale(points, 0.3, 0, 0, 0, c), 0.1);
  EXPECT_LT(commandScale(points, 0.3, 0, 0, 0, c), 1.0);
}
TEST(BrakingGuard, ClearSpaceAllowsCruise)
{
  EXPECT_DOUBLE_EQ(commandScale({}, .3, 0, .3, 0, Config{}), 1.0);
  EXPECT_DOUBLE_EQ(commandScale({{.8, 0}}, .3, 0, .3, 0, Config{}), 1.0);
}
TEST(BrakingGuard, BodyMarginAndRotation)
{
  EXPECT_DOUBLE_EQ(commandScale({{.34, 0}}, .3, 0, 0, 0, Config{}), 0.0);
  EXPECT_DOUBLE_EQ(commandScale({{0, .34}}, 0, .6, 0, 0, Config{}), 0.0);
  EXPECT_DOUBLE_EQ(commandScale({{0, .4}}, 0, .6, 0, 0, Config{}), 1.0);
}
TEST(BrakingGuard, SideObstacleDoesNotBecomeFrontalBrakingDistance)
{
  EXPECT_DOUBLE_EQ(commandScale({{0, .40}}, .3, 0, .3, 0, Config{}), 1.0);
}
TEST(BrakingGuard, ReverseChecksRear)
{
  EXPECT_LT(commandScale({{-.5, 0}}, -.3, 0, 0, 0, Config{}), 1.0);
  EXPECT_DOUBLE_EQ(commandScale({{-.5, 0}}, .3, 0, 0, 0, Config{}), 1.0);
}
TEST(BrakingGuard, CurvedMotionChecksSweptArc)
{
  // This point is beyond the straight corridor but lies on a left-turn arc.
  std::vector<Point> points{{.25, .36}};
  EXPECT_LT(commandScale(points, .3, 1.0, 0, 0, Config{}), 1.0);
  EXPECT_DOUBLE_EQ(commandScale(points, .3, -1.0, 0, 0, Config{}), 1.0);
}
TEST(BrakingGuard, MeasuredMotionCannotBeHiddenByNewCommand)
{
  EXPECT_DOUBLE_EQ(commandScale({{.45, 0}}, -.1, 0, .3, 0, Config{}), 0.0);
  EXPECT_DOUBLE_EQ(commandScale({{.45, 0}}, 0, .6, .3, 0, Config{}), 0.0);
}
TEST(BrakingGuard, SamplingCannotMissThinObstacle)
{
  Config c;
  c.radius = .001;
  c.margin = 0;
  EXPECT_LT(braking_guard::freeDistance({{.005, 0}}, .3, 0, .6, c), .01);
}
