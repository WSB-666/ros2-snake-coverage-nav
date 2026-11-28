#include "path_planning/coverage_grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>

namespace snake_planner
{
std::vector<int> CoverageGrid::escapeTo(const CoverageGrid & preferred, int start,
  double max_distance, const Check & check) const
{
  if (preferred.width_ != width_ || preferred.height_ != height_ ||
    preferred.resolution_ != resolution_ || !std::isfinite(max_distance) || max_distance <= 0)
  {
    throw std::invalid_argument("Incompatible escape grids or invalid escape distance");
  }
  if (!free(start)) {return {};}
  std::vector<int> queue{start};
  std::vector<uint8_t> visited(blocked_.size(), 0);
  visited[start] = 1;
  for (size_t i = 0; i < queue.size(); ++i) {
    if ((i % 256) == 0 && check) {check();}
    const int current = queue[i];
    if (preferred.free(current)) {return shortestPath(start, current, check);}
    const int x = current % width_, y = current / width_;
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        const int nx = x + dx, ny = y + dy;
        if (nx < 0 || nx >= width_ || ny < 0 || ny >= height_) {continue;}
        if (std::hypot(nx - start % width_, ny - start / width_) * resolution_ > max_distance) {continue;}
        const int cell = ny * width_ + nx;
        if (!visited[cell] && adjacent(current, cell)) {visited[cell] = 1;queue.push_back(cell);}
      }
    }
  }
  return {};
}

std::vector<int> CoverageGrid::shortestPath(int start, int goal, const Check & check) const
{
  if (!free(start) || !free(goal)) {return {};}
  const auto heuristic = [&](int i) {
      return std::hypot(i % width_ - goal % width_, i / width_ - goal / width_);
    };
  using Entry = std::pair<double, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
  std::vector<double> distance(blocked_.size(), std::numeric_limits<double>::infinity());
  std::vector<int> parent(blocked_.size(), -1);
  std::vector<uint8_t> closed(blocked_.size(), 0);
  distance[start] = 0;
  open.emplace(heuristic(start), start);
  size_t iterations = 0;
  while (!open.empty()) {
    if ((iterations++ % 256) == 0 && check) {check();}
    const int current = open.top().second;
    open.pop();
    if (closed[current]) {continue;}
    if (current == goal) {
      std::vector<int> route;
      for (int i = goal; i != -1; i = parent[i]) {route.push_back(i);}
      std::reverse(route.begin(), route.end());
      return route;
    }
    closed[current] = 1;
    const int x = current % width_, y = current / width_;
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        const int nx = x + dx, ny = y + dy;
        if ((!dx && !dy) || nx < 0 || nx >= width_ || ny < 0 || ny >= height_) {continue;}
        const int next = ny * width_ + nx;
        if (!adjacent(current, next)) {continue;}
        const double candidate = distance[current] + std::hypot(dx, dy);
        if (candidate < distance[next]) {
          distance[next] = candidate;
          parent[next] = current;
          open.emplace(candidate + heuristic(next), next);
        }
      }
    }
  }
  return {};
}

std::vector<int> CoverageGrid::repairRoute(int start, const std::vector<int> & remaining,
  const Check & check) const
{
  if (!free(start)) {return {};}
  std::vector<int> repaired{start};
  for (size_t i = 0; i < remaining.size(); ++i) {
    if ((i % 256) == 0 && check) {check();}
    const int cell = remaining[i];
    if (!free(cell) || cell == repaired.back()) {continue;}
    if (adjacent(repaired.back(), cell)) {
      repaired.push_back(cell);
    } else {
      const auto connector = shortestPath(repaired.back(), cell, check);
      // A newly closed doorway can make a later scan region unreachable. Let
      // the caller rebuild the reachable tasks instead of outputting a jump.
      if (connector.empty()) {return {};}
      repaired.insert(repaired.end(), connector.begin() + 1, connector.end());
    }
  }
  return repaired;
}

}  // namespace snake_planner
