#include "path_planning/coverage_grid.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace snake_planner
{
CoverageGrid::CoverageGrid(int width, int height, double resolution,
  const std::vector<uint8_t> & costs, double clearance, const Check & check)
: width_(width), height_(height), resolution_(resolution), blocked_(costs.size(), 0)
{
  if (width <= 0 || height <= 0 || !std::isfinite(resolution) || resolution <= 0 ||
    !std::isfinite(clearance) || clearance < 0 ||
    costs.size() != static_cast<size_t>(width) * height)
  {
    throw std::invalid_argument("Invalid coverage grid geometry or clearance");
  }
  // Include obstacle-cell extent and the space between adjacent route samples.
  const double radius = clearance / resolution + std::sqrt(2.0);
  const int cells = std::min(std::max(width, height), static_cast<int>(std::ceil(radius)));
  std::vector<std::pair<int, int>> offsets;
  for (int dy = -cells; dy <= cells; ++dy) {
    for (int dx = -cells; dx <= cells; ++dx) {
      if (std::hypot(dx, dy) <= radius) {offsets.emplace_back(dx, dy);}
    }
  }
  for (int y = 0; y < height; ++y) {
    if (check) {check();}
    for (int x = 0; x < width; ++x) {
      const int i = y * width + x;
      if (costs[i] >= 253) {blocked_[i] = 1;}
      if (std::min({x + 0.5, y + 0.5, width - x - 0.5, height - y - 0.5}) *
        resolution < clearance + resolution * 0.5)
      {
        blocked_[i] = 1;
      }
      // Inflate lethal and unknown cells ourselves so safety does not depend on
      // a particular Nav2 inflation-layer radius or cost scaling factor.
      if (costs[i] < 254) {continue;}
      for (const auto & offset : offsets) {
        const int nx = x + offset.first, ny = y + offset.second;
        if (nx >= 0 && nx < width && ny >= 0 && ny < height) {
          blocked_[ny * width + nx] = 1;
        }
      }
    }
  }
}

bool CoverageGrid::free(int cell) const
{
  return cell >= 0 && static_cast<size_t>(cell) < blocked_.size() && !blocked_[cell];
}

bool CoverageGrid::adjacent(int from, int to) const
{
  if (!free(from) || !free(to)) {return false;}
  const int x = from % width_, y = from / width_;
  const int nx = to % width_, ny = to / width_;
  if (std::abs(nx - x) > 1 || std::abs(ny - y) > 1) {return false;}
  // A diagonal may not squeeze between touching obstacle corners.
  return nx == x || ny == y || (free(y * width_ + nx) && free(ny * width_ + x));
}

std::vector<int> CoverageGrid::linePath(int start, int goal) const
{
  if (!free(start) || !free(goal)) {return {};}
  const int x = start % width_, y = start / width_;
  const int dx = goal % width_ - x, dy = goal / width_ - y;
  const int steps = std::max(1, 2 * std::max(std::abs(dx), std::abs(dy)));
  std::vector<int> line{start};
  for (int i = 1; i <= steps; ++i) {
    const double t = static_cast<double>(i) / steps;
    const int cell = static_cast<int>(std::lround(y + dy * t)) * width_ +
      static_cast<int>(std::lround(x + dx * t));
    if (cell == line.back()) {continue;}
    if (!adjacent(line.back(), cell)) {return {};}
    line.push_back(cell);
  }
  return line;
}

}  // namespace snake_planner
