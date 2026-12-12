#include "path_planning/coverage_grid.hpp"

#include <algorithm>
#include <stdexcept>
#include <unordered_map>

namespace snake_planner
{
std::vector<std::vector<int>> CoverageGrid::boundaryLoops(
  const std::vector<uint8_t> & reachable, const Check & check) const
{
  // Directed pixel edges keep reachable floor on the left. Trace every loop,
  // including obstacle islands and concave walls, rather than four extrema.
  struct Edge {int from, to, cell, direction;};
  std::vector<Edge> edges;
  std::unordered_map<int, std::vector<size_t>> outgoing;
  const auto vertex = [&](int x, int y) {return y * (width_ + 1) + x;};
  const auto add = [&](int x, int y, int nx, int ny, int cell, int direction) {
      outgoing[vertex(x, y)].push_back(edges.size());
      edges.push_back({vertex(x, y), vertex(nx, ny), cell, direction});
    };
  const auto inside = [&](int x, int y) {
      return x >= 0 && x < width_ && y >= 0 && y < height_ && reachable[y * width_ + x];
    };
  for (int y = 0; y < height_; ++y) {
    if (check) {check();}
    for (int x = 0; x < width_; ++x) {
      if (!inside(x, y)) {continue;}
      const int c = y * width_ + x;
      if (!inside(x, y - 1)) {add(x, y, x + 1, y, c, 0);}
      if (!inside(x + 1, y)) {add(x + 1, y, x + 1, y + 1, c, 1);}
      if (!inside(x, y + 1)) {add(x + 1, y + 1, x, y + 1, c, 2);}
      if (!inside(x - 1, y)) {add(x, y + 1, x, y, c, 3);}
    }
  }
  std::vector<uint8_t> used(edges.size(), 0);
  std::vector<std::vector<int>> loops;
  for (size_t first = 0; first < edges.size(); ++first) {
    if (used[first]) {continue;}
    std::vector<int> loop;
    size_t current = first;
    while (true) {
      if (check) {check();}
      const auto & edge = edges[current];
      used[current] = 1;
      if (loop.empty()) {loop.push_back(edge.cell);}
      if (loop.back() != edge.cell && adjacent(loop.back(), edge.cell)) {
        loop.push_back(edge.cell);
      } else if (loop.back() != edge.cell) {
        auto link = shortestPath(loop.back(), edge.cell, check);
        if (link.empty()) {throw std::runtime_error("Disconnected boundary contour");}
        loop.insert(loop.end(), link.begin() + 1, link.end());
      }
      // At a diagonal saddle, turn left first to keep the same free face.
      size_t next = edges.size();
      for (int turn : {1, 0, 3, 2}) {
        for (size_t candidate : outgoing.at(edge.to)) {
          if ((edges[candidate].direction - edge.direction + 4) % 4 == turn &&
            (!used[candidate] || candidate == first))
          {
            next = candidate;break;
          }
        }
        if (next != edges.size()) {break;}
      }
      if (next == edges.size()) {throw std::runtime_error("Open boundary contour");}
      if (next == first) {break;}
      current = next;
    }
    if (loop.back() != loop.front()) {
      auto link = shortestPath(loop.back(), loop.front(), check);
      if (link.empty()) {throw std::runtime_error("Cannot close boundary contour");}
      loop.insert(loop.end(), link.begin() + 1, link.end());
    }
    loops.push_back(std::move(loop));
  }
  return loops;
}
}  // namespace snake_planner
