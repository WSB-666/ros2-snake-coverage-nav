#ifndef TWIST_CONVERTER__BRAKING_GUARD_HPP_
#define TWIST_CONVERTER__BRAKING_GUARD_HPP_

#include <algorithm>
#include <cmath>
#include <vector>

namespace braking_guard
{
struct Point { double x, y; };
struct Config
{
  double radius = 0.27;
  double margin = 0.08;
  double reaction_time = 0.30;
  double deceleration = 0.40;
};

inline double stoppingDistance(double speed, const Config & c)
{
  speed = std::abs(speed);
  return speed * c.reaction_time + speed * speed / (2.0 * c.deceleration);
}

inline double speedForDistance(double distance, const Config & c)
{
  distance = std::max(0.0, distance);
  return 2.0 * distance / (std::sqrt(c.reaction_time * c.reaction_time +
         2.0 * distance / c.deceleration) + c.reaction_time);
}

// Earliest swept-circle collision along a constant-curvature differential-drive arc.
// Half a sampling step is added to the radius so obstacles cannot fall between samples.
inline double freeDistance(
  const std::vector<Point> & points, double v, double w, double horizon, const Config & c)
{
  constexpr double step = 0.01;
  const double radius = c.radius + c.margin + step / 2.0;
  const int count = static_cast<int>(std::ceil(horizon / step));
  for (int i = 0; i <= count; ++i) {
    const double s = std::min(i * step, horizon);
    double x, y;
    if (std::abs(w) < 1e-5 || std::abs(v) < 1e-5) {
      x = std::copysign(s, v);
      y = 0.0;
    } else {
      const double angle = w * s / std::abs(v);
      x = v / w * std::sin(angle);
      y = v / w * (1.0 - std::cos(angle));
    }
    for (const auto & p : points) {
      if (std::hypot(p.x - x, p.y - y) <= radius) {
        return std::max(0.0, s - step / 2.0);
      }
    }
  }
  return horizon;
}

inline double commandScale(
  const std::vector<Point> & points, double v, double w,
  double measured_v, double measured_w, const Config & c)
{
  // A circular footprint encloses every orientation during an in-place turn.
  if (std::abs(v) < 1e-5) {
    for (const auto & p : points) {
      if (std::hypot(p.x, p.y) <= c.radius + c.margin) {return 0.0;}
    }
    // Do not rotate through an obstacle while translational inertia remains.
    if (std::abs(measured_v) > 0.02 && freeDistance(points, measured_v, measured_w,
      stoppingDistance(measured_v, c) + 0.01, c) < stoppingDistance(measured_v, c))
    {return 0.0;}
    return 1.0;
  }
  const double horizon = std::min(2.0, std::max(0.6,
    stoppingDistance(std::max(std::abs(v), std::abs(measured_v)), c) + 0.1));
  const double free = freeDistance(points, v, w, horizon, c);
  // The measured arc may differ from a newly requested turn/reverse direction.
  if (std::abs(measured_v) > 0.02 && freeDistance(points, measured_v, measured_w,
    horizon, c) < stoppingDistance(measured_v, c))
  {return 0.0;}
  return std::clamp(speedForDistance(free, c) / std::abs(v), 0.0, 1.0);
}
}  // namespace braking_guard
#endif
