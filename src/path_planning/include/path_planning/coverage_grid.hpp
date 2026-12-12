#ifndef PATH_PLANNING__COVERAGE_GRID_HPP_
#define PATH_PLANNING__COVERAGE_GRID_HPP_

#include <cstdint>
#include <functional>
#include <limits>
#include <vector>

namespace snake_planner
{
// All routes use cell centers. Unknown cells and map edges are obstacles.
class CoverageGrid
{
public:
  using Check = std::function<void()>;
  CoverageGrid(int width, int height, double resolution,
    const std::vector<uint8_t> & costs, double clearance, const Check & check = {});
  bool free(int cell) const;
  bool adjacent(int from, int to) const;
  std::vector<int> linePath(int start, int goal) const;
  std::vector<int> escapeTo(const CoverageGrid & preferred, int start,
    double max_distance, const Check & check = {}) const;
  std::vector<int> shortestPath(int start, int goal, const Check & check = {}) const;
  // Direction-aware transit prefers established lanes and safe frontiers.
  std::vector<int> transitPath(int start, int goal,
    const std::vector<uint8_t> & lanes, int incoming = -1, int outgoing = -1,
    const Check & check = {}) const;
  // Optional ledger receives blocked/unreachable targets, in original order.
  // With a ledger, return the feasible prefix instead of discarding it when a
  // doorway closes. Call again with that ledger after obstacles clear.
  std::vector<int> repairRoute(int start, const std::vector<int> & remaining,
    const Check & check = {}, std::vector<int> * deferred = nullptr) const;
  // A finite entry yaw follows the incoming direction on the initial strip
  // and allows middle-side entries into later obstacle-bounded regions.
  // The horizontal flag selects the scan axis; the wrapper can choose it from yaw.
  std::vector<int> coverageRoute(int start, double spacing, bool horizontal,
    const std::vector<uint8_t> & covered = {}, const Check & check = {},
    bool boundary_pass = false,
    double entry_yaw = std::numeric_limits<double>::quiet_NaN()) const;
  // Preserve global scanline order. Obstacle gaps reconnect to the same line
  // before advancing to the next; no region or contour passes are inserted.
  std::vector<int> globalSnakeRoute(int start, double spacing, bool horizontal,
    const std::vector<uint8_t> & covered = {}, const Check & check = {},
    double entry_yaw = std::numeric_limits<double>::quiet_NaN()) const;
  int width() const {return width_;}
  int height() const {return height_;}
  double resolution() const {return resolution_;}

private:
  std::vector<std::vector<int>> boundaryLoops(
    const std::vector<uint8_t> & reachable, const Check & check) const;
  int width_, height_;
  double resolution_;
  std::vector<uint8_t> blocked_;
};
}  // namespace snake_planner
#endif
