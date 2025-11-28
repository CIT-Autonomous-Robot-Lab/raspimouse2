// SPDX-FileCopyrightText: 2025 Ryo Funai
// SPDX-License-Identifier: Apache-2.0

#include "raspimouse/odometry_utils.hpp"

#include <gtest/gtest.h>

using raspimouse::OdometryState;
using raspimouse::apply_odometry_increment;

TEST(OdometryUtilsTest, StraightOnlyIgnoresYaw)
{
  OdometryState state{0.0, 0.5, 1.0};
  apply_odometry_increment(1.0, 0.5, true, state);

  EXPECT_DOUBLE_EQ(state.x, 1.0);
  EXPECT_DOUBLE_EQ(state.y, 0.0);
  EXPECT_DOUBLE_EQ(state.theta, 0.0);
}

TEST(OdometryUtilsTest, NormalModeUsesYaw)
{
  OdometryState state{0.0, 0.0, 0.0};
  constexpr double half_pi = 1.5707963267948966;
  apply_odometry_increment(1.0, half_pi, false, state);

  EXPECT_NEAR(state.x, 0.0, 1e-6);
  EXPECT_NEAR(state.y, 1.0, 1e-6);
  EXPECT_NEAR(state.theta, half_pi, 1e-6);
}
