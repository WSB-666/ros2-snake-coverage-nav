#include "path_planning/coverage_grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace snake_planner
{
std::vector<int> CoverageGrid::coverageRoute(int start, double spacing, bool horizontal,
  const std::vector<uint8_t> & covered, const Check & check, bool boundary_pass) const
{
  if (!std::isfinite(spacing) || spacing <= 0 ||
    (!covered.empty() && covered.size() != blocked_.size()))
  {
    throw std::invalid_argument("Invalid scan spacing or coverage mask");
  }
  if (!free(start)) {return {};}
  std::vector<uint8_t> reachable(blocked_.size(), 0);
  std::vector<int> queue{start};
  reachable[start] = 1;
  int min_row = horizontal ? start / width_ : start % width_;
  int max_row = min_row;
  for (size_t i = 0; i < queue.size(); ++i) {
    if ((i % 256) == 0 && check) {check();}
    const int current = queue[i], x = current % width_, y = current / width_;
    const int row = horizontal ? y : x;
    min_row = std::min(min_row, row);max_row = std::max(max_row, row);
    for (const auto & d : std::vector<std::pair<int, int>>{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}) {
      const int nx = x + d.first, ny = y + d.second;
      if (nx < 0 || nx >= width_ || ny < 0 || ny >= height_) {continue;}
      const int next = ny * width_ + nx;
      if (free(next) && !reachable[next]) {reachable[next] = 1;queue.push_back(next);}
    }
  }
  // Each strip is split wherever a wall, unknown area, or covered cell intervenes.
  std::vector<std::vector<int>> segments;
  const int stride = std::max(1, static_cast<int>(std::floor(spacing / resolution_)));
  for (int row = min_row;; row = std::min(max_row, row + stride)) {
    if (check) {check();}
    std::vector<int> run;
    const int length = horizontal ? width_ : height_;
    for (int col = 0; col <= length; ++col) {
      const int cell = horizontal ? row * width_ + col : col * width_ + row;
      if (col < length && reachable[cell] && (covered.empty() || !covered[cell])) {
        run.push_back(cell);
      } else if (!run.empty()) {
        segments.push_back(std::move(run));run.clear();
      }
    }
    if (row == max_row) {break;}
  }
  std::vector<std::vector<int>> borders;
  if (boundary_pass) {
    std::vector<int> low_y(width_, height_), high_y(width_, -1);
    std::vector<int> low_x(height_, width_), high_x(height_, -1);
    for (const int cell : queue) {
      const int x = cell % width_, y = cell / width_;
      low_y[x] = std::min(low_y[x], y);high_y[x] = std::max(high_y[x], y);
      low_x[y] = std::min(low_x[y], x);high_x[y] = std::max(high_x[y], x);
    }
    const auto side = [&](const std::vector<int> & limits, bool columns, bool reverse) {
        std::vector<int> run;
        for (size_t i = 0; i <= limits.size(); ++i) {
          if ((i % 256) == 0 && check) {check();}
          int cell = -1;
          if (i < limits.size()) {
            const int axis = reverse ? limits.size() - 1 - i : i;
            const int edge = limits[axis];
            if (edge >= 0 && edge < (columns ? height_ : width_)) {
              cell = columns ? edge * width_ + axis : axis * width_ + edge;
            }
          }
          if (cell >= 0 && (covered.empty() || !covered[cell])) {
            if (!run.empty() && !adjacent(run.back(), cell)) {
              borders.push_back(std::move(run));run.clear();
            }
            run.push_back(cell);
          } else if (!run.empty()) {
            borders.push_back(std::move(run));run.clear();
          }
        }
      };
    // Follow the outer reachable frontier of each row/column. A small wall
    // protrusion must shift the pass inward locally, not erase that whole side.
    // Large gaps are split and joined with collision-checked A* connectors.
    side(low_y, true, false);
    side(high_x, false, false);
    side(high_y, true, true);
    side(low_x, false, true);
  }
  if (segments.empty() && borders.empty()) {return {start};}

  // Split the closest strip at its nearest point: start near the robot rather
  // than forcing an initial trip to a fixed map corner. Both halves remain tasks.
  size_t first = 0, split = 0;
  double best = std::numeric_limits<double>::infinity();
  for (size_t s = 0; s < segments.size(); ++s) {
    for (size_t p = 0; p < segments[s].size(); ++p) {
      const int cell = segments[s][p];
      const double d = std::hypot(cell % width_ - start % width_, cell / width_ - start / width_);
      if (d < best) {best = d;first = s;split = p;}
    }
  }
  if (!segments.empty()) {
    const auto original = segments[first];
    segments[first] = std::vector<int>(original.begin(), original.begin() + split + 1);
    if (split + 1 < original.size()) {
      segments.emplace_back(original.begin() + split, original.end());
    }
  }

  std::vector<int> route{start};
  const auto append_segments = [&](std::vector<std::vector<int>> & tasks) {
    while (!tasks.empty()) {
      if (check) {check();}
      const int current = route.back();
      size_t selected = 0;
      bool reverse = false;
      best = std::numeric_limits<double>::infinity();
      for (size_t s = 0; s < tasks.size(); ++s) {
        for (int end = 0; end < 2; ++end) {
          const int cell = end ? tasks[s].back() : tasks[s].front();
          const double d = std::hypot(cell % width_ - current % width_, cell / width_ - current / width_);
          if (d < best) {best = d;selected = s;reverse = end != 0;}
        }
      }
      auto segment = std::move(tasks[selected]);
      tasks.erase(tasks.begin() + selected);
      if (reverse) {std::reverse(segment.begin(), segment.end());}
      auto connector = shortestPath(current, segment.front(), check);
      if (connector.empty()) {throw std::runtime_error("Reachable scan segment has no connector");}
      route.insert(route.end(), connector.begin() + 1, connector.end());
      route.insert(route.end(), segment.begin() + 1, segment.end());
    }
  };
  append_segments(segments);
  append_segments(borders);
  return route;
}
}  // namespace snake_planner
