#ifndef OPENARMX_CARTESIAN_TRAJECTORY_ACTION__SPEED_LIMIT_HPP_
#define OPENARMX_CARTESIAN_TRAJECTORY_ACTION__SPEED_LIMIT_HPP_

#include <cmath>

namespace openarmx_cartesian_trajectory_action
{
inline bool segment_within_speed_limits(
  double distance_m, double angle_rad, double duration_s,
  double max_linear_speed_m_s, double max_angular_speed_rad_s)
{
  if (!std::isfinite(distance_m) || !std::isfinite(angle_rad) ||
    !std::isfinite(duration_s) || !std::isfinite(max_linear_speed_m_s) ||
    !std::isfinite(max_angular_speed_rad_s) || distance_m < 0.0 || angle_rad < 0.0 ||
    duration_s <= 0.0 || max_linear_speed_m_s <= 0.0 || max_angular_speed_rad_s <= 0.0)
  {
    return false;
  }

  constexpr double peak_speed_ratio = 1.5;
  constexpr double tolerance = 1e-9;
  return peak_speed_ratio * distance_m / duration_s <= max_linear_speed_m_s + tolerance &&
         peak_speed_ratio * angle_rad / duration_s <= max_angular_speed_rad_s + tolerance;
}
}  // namespace openarmx_cartesian_trajectory_action

#endif
