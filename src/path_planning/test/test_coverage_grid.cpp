#include "path_planning/coverage_grid.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <vector>
using snake_planner::CoverageGrid;

namespace
{
std::vector<uint8_t> room(int w, int h)
{
  std::vector<uint8_t> costs(w * h, 0);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      if (!x || !y || x == w - 1 || y == h - 1) {costs[y * w + x] = 254;}
    }
  }
  return costs;
}
void checkRoute(const CoverageGrid & grid, const std::vector<int> & route,
  const std::vector<uint8_t> & costs, double clearance)
{
  ASSERT_FALSE(route.empty());
  for (size_t i = 0; i < route.size(); ++i) {
    ASSERT_TRUE(grid.free(route[i]));
    if (i) {ASSERT_TRUE(grid.adjacent(route[i - 1], route[i]));}
    // Independently check the swept circular footprint along every edge against
    // the axis-aligned occupied cell squares, not just against the planner mask.
    const int a = i ? route[i - 1] : route[i], b = route[i];
    for (int k = 0; k <= 4; ++k) {
      const double t = k / 4.0;
      const double x = (a % grid.width() + 0.5 + (b % grid.width() - a % grid.width()) * t) * grid.resolution();
      const double y = (a / grid.width() + 0.5 + (b / grid.width() - a / grid.width()) * t) * grid.resolution();
      const int range = static_cast<int>(std::ceil(clearance / grid.resolution())) + 2;
      const int cx = static_cast<int>(x / grid.resolution()), cy = static_cast<int>(y / grid.resolution());
      for (int oy = std::max(0, cy - range); oy < std::min(grid.height(), cy + range + 1); ++oy) {
        for (int ox = std::max(0, cx - range); ox < std::min(grid.width(), cx + range + 1); ++ox) {
          if (costs[oy * grid.width() + ox] < 254) {continue;}
          const double dx = std::max({ox * grid.resolution() - x, 0.0, x - (ox + 1) * grid.resolution()});
          const double dy = std::max({oy * grid.resolution() - y, 0.0, y - (oy + 1) * grid.resolution()});
          ASSERT_GE(std::hypot(dx, dy) + 1e-9, clearance);
        }
      }
    }
  }
}
}

TEST(Coverage, InternalObstacleAndBothScanDirections)
{
  const int w = 64, h = 48;
  auto costs = room(w, h);
  for (int y = 15; y <= 30; ++y) {
    for (int x = 27; x <= 35; ++x) {costs[y * w + x] = 254;}
  }
  CoverageGrid grid(w, h, 0.1, costs, 0.3);
  for (bool horizontal : {true, false}) {
    auto route = grid.coverageRoute(24 * w + 15, 0.5, horizontal);
    checkRoute(grid, route, costs, 0.3);
    std::set<int> visited(route.begin(), route.end());
    int lo = 1000, hi = -1;
    for (int cell = 0; cell < w * h; ++cell) {
      if (grid.free(cell)) {lo = std::min(lo, horizontal ? cell / w : cell % w);hi = std::max(hi, horizontal ? cell / w : cell % w);}
    }
    for (int row = lo;; row = std::min(hi, row + 5)) {
      for (int col = 0; col < (horizontal ? w : h); ++col) {
        const int cell = horizontal ? row * w + col : col * w + row;
        if (grid.free(cell)) {EXPECT_EQ(visited.count(cell), 1u);}
      }
      if (row == hi) {break;}
    }
  }
}

TEST(Coverage, ConnectorGoesThroughDoorInsteadOfCrossingWall)
{
  const int w = 60, h = 60;
  auto costs = room(w, h);
  for (int y = 1; y < h - 1; ++y) {
    if (y < 38 || y > 49) {costs[y * w + 30] = 254;}
  }
  CoverageGrid grid(w, h, 0.1, costs, 0.25);
  const auto route = grid.shortestPath(15 * w + 15, 15 * w + 45);
  checkRoute(grid, route, costs, 0.25);
  EXPECT_TRUE(std::any_of(route.begin(), route.end(), [=](int c) {return c / w >= 38;}));
}

TEST(Coverage, UnreachableRoomIsExcluded)
{
  const int w = 48, h = 40;
  auto costs = room(w, h);
  for (int y = 0; y < h; ++y) {costs[y * w + 24] = 254;}
  CoverageGrid grid(w, h, 0.1, costs, 0.2);
  EXPECT_TRUE(grid.shortestPath(20 * w + 10, 20 * w + 36).empty());
  const auto route = grid.coverageRoute(20 * w + 10, 0.4, true);
  checkRoute(grid, route, costs, 0.2);
  for (int c : route) {EXPECT_LT(c % w, 24);}
}

TEST(Coverage, UnknownIsNotTraversable)
{
  auto costs = room(40, 40);
  for (int y = 10; y < 30; ++y) {
    for (int x = 18; x < 23; ++x) {costs[y * 40 + x] = 255;}
  }
  CoverageGrid grid(40, 40, 0.1, costs, 0.2);
  checkRoute(grid, grid.coverageRoute(20 * 40 + 9, 0.4, true), costs, 0.2);
}

TEST(Coverage, NarrowPassageIsRejectedForRobotWidth)
{
  auto costs = room(40, 40);
  for (int y = 0; y < 40; ++y) {
    if (y < 18 || y > 21) {costs[y * 40 + 20] = 254;}
  }
  CoverageGrid grid(40, 40, 0.1, costs, 0.3);
  EXPECT_TRUE(grid.shortestPath(20 * 40 + 9, 20 * 40 + 30).empty());
}

TEST(Coverage, StartsNearMiddleWithoutDiscardingOtherHalf)
{
  auto costs = room(60, 40);
  CoverageGrid grid(60, 40, 0.1, costs, 0.2);
  const int start = 20 * 60 + 30;
  const auto route = grid.coverageRoute(start, 0.5, true);
  ASSERT_GT(route.size(), 10u);
  // Initial approach reaches the closest scan row with negligible horizontal travel.
  for (size_t i = 0; i < 3; ++i) {EXPECT_LE(std::abs(route[i] % 60 - 30), 2);}
  EXPECT_TRUE(std::any_of(route.begin(), route.end(), [](int c) {return c % 60 < 10;}));
  EXPECT_TRUE(std::any_of(route.begin(), route.end(), [](int c) {return c % 60 > 50;}));
}

TEST(Coverage, DoesNotCutDiagonalCorners)
{
  std::vector<uint8_t> costs(25, 0);costs[1] = 254;costs[5] = 254;
  CoverageGrid grid(5, 5, 1.0, costs, 0.0);
  EXPECT_FALSE(grid.adjacent(0, 6));
  EXPECT_FALSE(grid.adjacent(4, 5));  // Row wrap is not adjacency.
}

TEST(Coverage, OccupiedStartFailsAndCompletedMaskIsStable)
{
  auto costs = room(30, 30);
  CoverageGrid grid(30, 30, 0.1, costs, 0.2);
  EXPECT_TRUE(grid.coverageRoute(0, 0.5, true).empty());
  std::vector<uint8_t> covered(900, 1);
  const auto route = grid.coverageRoute(450 + 15, 0.5, true, covered);
  EXPECT_EQ(route, std::vector<int>({465}));
}

TEST(Coverage, CancellationAndInvalidParameters)
{
  auto costs = room(30, 30);
  CoverageGrid grid(30, 30, 0.1, costs, 0.2);
  EXPECT_THROW(grid.coverageRoute(465, 0, true), std::invalid_argument);
  EXPECT_THROW(grid.coverageRoute(465, 0.5, true, {}, [] {throw std::runtime_error("cancel");}), std::runtime_error);
  EXPECT_THROW(CoverageGrid(30, 30, 0.0, costs, 0.2), std::invalid_argument);
}

TEST(Coverage, LocalRepairPreservesRemainingScanOrderAndEndpoint)
{
  const int w = 70, h = 50;
  auto costs = room(w, h);
  CoverageGrid before(w, h, 0.1, costs, 0.3);
  std::vector<int> remaining;
  for (int x = 8; x <= 60; ++x) {remaining.push_back(25 * w + x);}
  for (int y = 25; y <= 40; ++y) {remaining.push_back(y * w + 60);}
  for (int y = 23; y <= 27; ++y) {
    for (int x = 30; x <= 34; ++x) {costs[y * w + x] = 254;}
  }
  CoverageGrid after(w, h, 0.1, costs, 0.3);
  const auto repaired = after.repairRoute(remaining.front(), remaining);
  checkRoute(after, repaired, costs, 0.3);
  EXPECT_EQ(repaired.back(), remaining.back());
  size_t cursor = 0;
  for (int cell : remaining) {
    if (!after.free(cell)) {continue;}
    while (cursor < repaired.size() && repaired[cursor] != cell) {++cursor;}
    ASSERT_LT(cursor, repaired.size()) << "Remaining scan order was lost";
  }
}

TEST(Coverage, LocalRepairReportsDisconnectedTasks)
{
  const int w = 48, h = 40;
  auto costs = room(w, h);
  for (int y = 0; y < h; ++y) {costs[y * w + 24] = 254;}
  CoverageGrid grid(w, h, 0.1, costs, 0.2);
  EXPECT_TRUE(grid.repairRoute(20 * w + 10, {20 * w + 10, 20 * w + 36}).empty());
}

TEST(Coverage, NearPointShortcutIsCollisionChecked)
{
  auto costs = room(60, 50);
  for (int y = 20; y <= 30; ++y) {costs[y * 60 + 30] = 254;}
  CoverageGrid grid(60, 50, 0.1, costs, 0.25);
  EXPECT_TRUE(grid.linePath(25 * 60 + 20, 25 * 60 + 40).empty());
  const auto line = grid.linePath(10 * 60 + 10, 15 * 60 + 20);
  checkRoute(grid, line, costs, 0.25);
}

TEST(Coverage, EscapeComfortBufferWithoutIgnoringPhysicalFootprint)
{
  const int w = 40, h = 40;
  auto costs = room(w, h);
  CoverageGrid preferred(w, h, .1, costs, .5);
  CoverageGrid transit(w, h, .1, costs, .3);
  const int start = 5 * w + 20;
  ASSERT_FALSE(preferred.free(start));
  ASSERT_TRUE(transit.free(start));
  const auto escape = transit.escapeTo(preferred, start, 1.0);
  checkRoute(transit, escape, costs, .3);
  EXPECT_TRUE(preferred.free(escape.back()));
  EXPECT_TRUE(transit.escapeTo(preferred, start, .05).empty());
  EXPECT_TRUE(transit.escapeTo(preferred, 1 * w + 20, 1.0).empty());
}

TEST(Coverage, BoundaryPassFinishesWithAllFourOuterSides)
{
  const int w = 60, h = 45;
  const auto costs = room(w, h);
  CoverageGrid grid(w, h, .1, costs, .35);
  const int start = 22 * w + 30;
  const auto plain = grid.coverageRoute(start, .5, true);
  const auto with_border = grid.coverageRoute(start, .5, true, {}, {}, true);
  checkRoute(grid, with_border, costs, .35);
  ASSERT_GT(with_border.size(), plain.size());
  EXPECT_TRUE(std::equal(plain.begin(), plain.end(), with_border.begin()));
  int min_x = w, max_x = 0, min_y = h, max_y = 0;
  for (int cell = 0; cell < w * h; ++cell) {
    if (!grid.free(cell)) {continue;}
    min_x = std::min(min_x, cell % w);max_x = std::max(max_x, cell % w);
    min_y = std::min(min_y, cell / w);max_y = std::max(max_y, cell / w);
  }
  // Check the appended phase, not incidental endpoints in the ordinary snake.
  std::set<int> border(with_border.begin() + plain.size() - 1, with_border.end());
  for (int x = min_x; x <= max_x; ++x) {
    EXPECT_EQ(border.count(min_y * w + x), 1u);
    EXPECT_EQ(border.count(max_y * w + x), 1u);
  }
  for (int y = min_y; y <= max_y; ++y) {
    EXPECT_EQ(border.count(y * w + min_x), 1u);
    EXPECT_EQ(border.count(y * w + max_x), 1u);
  }
}

TEST(Coverage, BoundaryPassSplitsObstaclesAndPreservesConnectivity)
{
  const int w = 60, h = 45;
  auto costs = room(w, h);
  for (int y = 1; y < 18; ++y) {
    for (int x = 23; x < 32; ++x) {costs[y * w + x] = 254;}
  }
  CoverageGrid grid(w, h, .1, costs, .35);
  for (bool horizontal : {true, false}) {
    checkRoute(grid, grid.coverageRoute(25 * w + 15, .5, horizontal, {}, {}, true), costs, .35);
  }
}

TEST(Coverage, BoundaryOnlyRemainderAndCompletedMask)
{
  const int w = 60, h = 45;
  const auto costs = room(w, h);
  CoverageGrid grid(w, h, .1, costs, .35);
  const int start = 22 * w + 30;
  std::vector<uint8_t> covered(w * h, 0);
  for (int cell : grid.coverageRoute(start, .5, true)) {covered[cell] = 1;}
  const auto remaining = grid.coverageRoute(start, .5, true, covered, {}, true);
  ASSERT_GT(remaining.size(), 1u);
  checkRoute(grid, remaining, costs, .35);
  std::fill(covered.begin(), covered.end(), 1);
  EXPECT_EQ(grid.coverageRoute(start, .5, true, covered, {}, true), std::vector<int>({start}));
}

TEST(Coverage, WallProtrusionKeepsLocallyShiftedBoundaryPass)
{
  const int w = 60, h = 45;
  auto costs = room(w, h);
  for (int y = 1; y <= 3; ++y) {costs[y * w + 29] = 254;}
  CoverageGrid grid(w, h, .1, costs, .35);
  const int start = 22 * w + 30;
  const auto plain = grid.coverageRoute(start, .5, true);
  const auto perimeter = grid.coverageRoute(start, .5, true, {}, {}, true);
  checkRoute(grid, perimeter, costs, .35);
  std::set<int> tail(perimeter.begin() + plain.size() - 1, perimeter.end());
  for (int x = 0; x < w; ++x) {
    for (int y = 0; y < h; ++y) {
      const int cell = y * w + x;
      if (grid.free(cell)) {
        EXPECT_EQ(tail.count(cell), 1u) << "Missing shifted boundary at column " << x;
        break;
      }
    }
  }
}
