// Copyright 2026 CME Research
// SPDX-License-Identifier: GPL-3.0-only

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "cmeresearch_robot_state/standstill.hpp"

using cmeresearch_robot_state::check_standstill;
using cmeresearch_robot_state::has_wheel_joint;
using cmeresearch_robot_state::is_wheel_joint;

namespace
{
const std::vector<std::string> kNames = {
  "front_left_wheel_joint", "front_right_wheel_joint", "lidar_joint"};
}  // namespace

TEST(Standstill, WheelJointSuffix)
{
  EXPECT_TRUE(is_wheel_joint("rear_left_wheel_joint"));
  EXPECT_FALSE(is_wheel_joint("wheel_joint_base"));
  EXPECT_FALSE(is_wheel_joint("_wheel_join"));
  EXPECT_TRUE(has_wheel_joint(kNames));
  EXPECT_FALSE(has_wheel_joint({"lidar_joint"}));
}

TEST(Standstill, NothingReceivedIsRefused)
{
  const auto r = check_standstill(false, {}, {}, 0.0, 0.05, 0.5);
  EXPECT_FALSE(r.standing_still);
  EXPECT_FALSE(r.reason.empty());
}

TEST(Standstill, AllWheelsBelowThreshold)
{
  // Non-wheel joints may move.
  const auto r = check_standstill(true, kNames, {0.01, -0.049, 3.0}, 0.1, 0.05, 0.5);
  EXPECT_TRUE(r.standing_still) << r.reason;
  EXPECT_TRUE(r.reason.empty());
}

TEST(Standstill, MovingWheelIsRefused)
{
  const auto r = check_standstill(true, kNames, {0.0, -0.2, 0.0}, 0.1, 0.05, 0.5);
  EXPECT_FALSE(r.standing_still);
  EXPECT_NE(r.reason.find("front_right_wheel_joint"), std::string::npos);
}

TEST(Standstill, ThresholdIsExclusive)
{
  EXPECT_FALSE(check_standstill(true, kNames, {0.05, 0.0, 0.0}, 0.1, 0.05, 0.5).standing_still);
}

TEST(Standstill, StaleDataIsRefused)
{
  const auto r = check_standstill(true, kNames, {0.0, 0.0, 0.0}, 0.6, 0.05, 0.5);
  EXPECT_FALSE(r.standing_still);
  EXPECT_NE(r.reason.find("too old"), std::string::npos);
}

TEST(Standstill, MissingVelocityIsRefused)
{
  EXPECT_FALSE(check_standstill(true, kNames, {}, 0.1, 0.05, 0.5).standing_still);
  EXPECT_FALSE(check_standstill(true, kNames, {0.0}, 0.1, 0.05, 0.5).standing_still);
}
