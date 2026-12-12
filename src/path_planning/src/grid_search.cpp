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

std::vector<int> CoverageGrid::transitPath(int start, int goal,
  const std::vector<uint8_t> & lanes, int incoming, int outgoing, const Check & check) const
{
  if (lanes.size() != blocked_.size()) {throw std::invalid_argument("Invalid transit lane mask");}
  const auto shortest = shortestPath(start, goal, check);
  if (shortest.size() < 2) {return shortest;}
  // Heading is part of the search state: a turn has a cost independent of the
  // number of grid samples. Cardinal moves favor clear, straight aisle transfers.
  constexpr int dx[4] = {1, 0, -1, 0}, dy[4] = {0, 1, 0, -1};
  const auto heading = [&](int from, int to) {
      if (!free(from) || !free(to) || from == to) {return -1;}
      const int x = to % width_ - from % width_, y = to / width_ - from / width_;
      return std::abs(x) >= std::abs(y) ? (x >= 0 ? 0 : 2) : (y >= 0 ? 1 : 3);
    };
  const int first_heading = heading(incoming, start), last_heading = heading(goal, outgoing);
  const auto turnCost = [](int a, int b) {
      if (a < 0 || b < 0) {return 0.0;}
      const int d = std::abs(a - b);
      return 0.25 * std::min(d, 4 - d);
    };
  const auto heuristic = [&](int c) {
      return (std::abs(c % width_ - goal % width_) +
             std::abs(c / width_ - goal / width_)) * resolution_;
    };
  using Entry = std::pair<double, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
  std::vector<double> cost(blocked_.size() * 4, std::numeric_limits<double>::infinity());
  std::vector<int> parent(cost.size(), -1);
  for (int d = 0; d < 4; ++d) {
    const int state = start * 4 + d;
    cost[state] = turnCost(first_heading, d);
    open.emplace(cost[state] + heuristic(start), state);
  }
  int finish = -1;
  double best = std::numeric_limits<double>::infinity();
  size_t iterations = 0;
  while (!open.empty()) {
    if ((iterations++ % 256) == 0 && check) {check();}
    const auto [estimate, state] = open.top();open.pop();
    if (estimate >= best) {break;}
    const int current = state / 4, previous_heading = state % 4;
    if (estimate > cost[state] + heuristic(current) + 1e-9) {continue;}
    if (current == goal) {
      const double total = cost[state] + turnCost(previous_heading, last_heading);
      if (total < best) {best = total;finish = state;}
      continue;
    }
    const int x = current % width_, y = current / width_;
    for (int d = 0; d < 4; ++d) {
      const int nx = x + dx[d], ny = y + dy[d];
      if (nx < 0 || nx >= width_ || ny < 0 || ny >= height_) {continue;}
      const int next = ny * width_ + nx;
      if (!adjacent(current, next)) {continue;}
      // Staying on an established lane or next to the SAFE mask boundary is a
      // soft preference. Neither raw yellow cost nor red inscribed cells relax
      // the footprint collision mask used by every edge above.
      const bool frontier = !free(next - 1) || !free(next + 1) ||
        !free(next - width_) || !free(next + width_);
      const double step = resolution_ * (lanes[next] || frontier ? 1.0 : 1.6);
      const double candidate = cost[state] + step + turnCost(previous_heading, d);
      const int successor = next * 4 + d;
      if (candidate < cost[successor]) {
        cost[successor] = candidate;parent[successor] = state;
        open.emplace(candidate + heuristic(next), successor);
      }
    }
  }
  if (finish < 0) {return shortest;}
  std::vector<int> path;
  for (int state = finish; state >= 0; state = parent[state]) {path.push_back(state / 4);}
  std::reverse(path.begin(), path.end());
  const auto length = [&](const std::vector<int> & cells) {
      double result = 0;
      for (size_t i = 1; i < cells.size(); ++i) {
        result += std::hypot(cells[i] % width_ - cells[i - 1] % width_,
          cells[i] / width_ - cells[i - 1] / width_) * resolution_;
      }
      return result;
    };
  // Preferences must not cause an arbitrarily long wall-following detour.
  return length(path) <= 1.5 * length(shortest) + 0.30 ? path : shortest;
}

std::vector<int> CoverageGrid::repairRoute(int start, const std::vector<int> & remaining,
  const Check & check, std::vector<int> * deferred) const
{
  if (deferred) {deferred->clear();}
  if (!free(start)) {
    if (deferred) {*deferred = remaining;}
    return {};
  }
  std::vector<int> repaired{start};
  std::vector<uint8_t> lanes(blocked_.size(), 0);
  for (int c : remaining) {if (free(c)) {lanes[c] = 1;}}
  for (size_t i = 0; i < remaining.size(); ++i) {
    if ((i % 256) == 0 && check) {check();}
    const int cell = remaining[i];
    if (!free(cell)) {
      if (deferred) {deferred->push_back(cell);}
      continue;
    }
    if (cell == repaired.back()) {continue;}
    if (adjacent(repaired.back(), cell)) {
      repaired.push_back(cell);
    } else {
      const auto connector = transitPath(repaired.back(), cell, lanes,
        repaired.size() > 1 ? repaired[repaired.size() - 2] : -1,
        i + 1 < remaining.size() ? remaining[i + 1] : -1, check);
      // A closed doorway defers the unreachable suffix when a ledger is
      // provided; legacy callers can rebuild instead. Never output a jump.
      if (connector.empty()) {
        if (!deferred) {return {};}
        deferred->insert(deferred->end(), remaining.begin() + i, remaining.end());
        return repaired;
      }
      repaired.insert(repaired.end(), connector.begin() + 1, connector.end());
    }
  }
  return repaired;
}

}  // namespace snake_planner
