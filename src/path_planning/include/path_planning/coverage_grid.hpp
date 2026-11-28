#ifndef PATH_PLANNING__COVERAGE_GRID_HPP_
#define PATH_PLANNING__COVERAGE_GRID_HPP_

#include <cstdint>
#include <functional>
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
  std::vector<int> repairRoute(int start, const std::vector<int> & remaining,
    const Check & check = {}) const;
  std::vector<int> coverageRoute(int start, double spacing, bool horizontal,
    const std::vector<uint8_t> & covered = {}, const Check & check = {},
    bool boundary_pass = false) const;
  int width() const {return width_;}
  int height() const {return height_;}
  double resolution() const {return resolution_;}

private:
  int width_, height_;
  double resolution_;
  std::vector<uint8_t> blocked_;
};
}  // namespace snake_planner
#endif
