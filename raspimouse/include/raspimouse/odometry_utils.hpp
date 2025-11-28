// SPDX-FileCopyrightText: 2025 Ryo Funai
// SPDX-License-Identifier: Apache-2.0

#ifndef RASPIMOUSE__ODOMETRY_UTILS_HPP_
#define RASPIMOUSE__ODOMETRY_UTILS_HPP_

#include <cmath>

namespace raspimouse
{

struct OdometryState
{
  double x;
  double y;
  double theta;
};

inline void apply_odometry_increment(
  double average_distance, double delta_theta, bool straight_only, OdometryState & state)
{
  if (straight_only) {
    state.x += average_distance;
    state.y = 0.0;
    state.theta = 0.0;
    return;
  }

  state.theta += delta_theta;
  state.x += average_distance * std::cos(state.theta);
  state.y += average_distance * std::sin(state.theta);
}

}  // namespace raspimouse

#endif  // RASPIMOUSE__ODOMETRY_UTILS_HPP_
