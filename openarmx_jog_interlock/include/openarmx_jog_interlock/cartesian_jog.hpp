#pragma once

#include <tf2/LinearMath/Transform.h>
#include <algorithm>
#include <array>
#include <cmath>

// Cartesian jogging shared by the RViz panel and Web worker. The caller seeds
// the selected tool from TF on press and owns all session and fault handling.
namespace openarmx_jog_interlock::cartesian {
using Axes = std::array<double, 6>;  // X, Y, Z, Roll, Pitch, Yaw
constexpr double radians = 0.017453292519943295;
constexpr double linearSpeed(int tenths_mm_s) { return tenths_mm_s * .0001; }
constexpr double angularSpeed(int tenths_deg_s) { return tenths_deg_s * .1 * radians; }

inline double tickSeconds(double elapsed) { return std::clamp(elapsed, .001, .050); }

// Increments are expressed in metres and radians. Preserve RViz's simultaneous
// axis order, rotating around the selected tool origin in both frame modes.
inline void integrate(tf2::Transform& target, const Axes& axes, bool tool_mode, double linear,
                      double angular) {
  const tf2::Vector3 translation(axes[0] * linear, axes[1] * linear, axes[2] * linear);
  tf2::Quaternion rotation(0, 0, 0, 1);
  for (size_t i = 0; i < 3; ++i) {
    const double amount = axes[i + 3] * angular;
    if (std::abs(amount) < 1e-12) continue;
    tf2::Vector3 axis(0, 0, 0);
    axis[i] = 1;
    rotation *= tf2::Quaternion(axis, amount);
  }
  const auto q = target.getRotation();
  target.getOrigin() += tool_mode ? tf2::quatRotate(q, translation) : translation;
  target.setRotation((tool_mode ? q * rotation : rotation * q).normalized());
}
}  // namespace openarmx_jog_interlock::cartesian
