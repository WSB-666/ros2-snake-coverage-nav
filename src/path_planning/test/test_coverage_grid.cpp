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

TEST(Coverage, BoundaryPassIncludesIslandAndConcaveFrontiers)
{
  const int w = 70, h = 55;
  auto costs = room(w, h);
  for (int y = 20; y <= 32; ++y) {
    for (int x = 27; x <= 36; ++x) {costs[y * w + x] = 254;}
  }
  // A wall protrusion gives the outer contour a concave bend as well.
  for (int y = 1; y < 14; ++y) {
    for (int x = 48; x < 53; ++x) {costs[y * w + x] = 254;}
  }
  CoverageGrid grid(w, h, .1, costs, .3);
  for (bool horizontal : {true, false}) {
    const int start = 28 * w + 12;
    const auto interior = grid.coverageRoute(start, .5, horizontal);
    const auto full = grid.coverageRoute(start, .5, horizontal, {}, {}, true);
    checkRoute(grid, full, costs, .3);
    ASSERT_GE(full.size(), interior.size());
    const std::set<int> perimeter(full.begin() + interior.size() - 1, full.end());
    for (int c = 0; c < w * h; ++c) {
      if (!grid.free(c)) {continue;}
      const int x = c % w, y = c / w;
      if (!grid.free(c - 1) || !grid.free(c + 1) || !grid.free(c - w) ||
        !grid.free(c + w) || x == 0 || x == w - 1 || y == 0 || y == h - 1)
      {
        EXPECT_EQ(perimeter.count(c), 1u) << "Missing actual frontier cell " << c;
      }
    }
  }
}

TEST(Coverage, SweepsOneSideOfIslandWithoutInterleavingOtherSide)
{
  const int w = 80, h = 64;
  auto costs = room(w, h);
  for (int y = 18; y <= 44; ++y) {
    for (int x = 36; x <= 43; ++x) {costs[y * w + x] = 254;}
  }
  CoverageGrid grid(w, h, .1, costs, .2);
  const auto route = grid.coverageRoute(30 * w + 15, .5, true);
  checkRoute(grid, route, costs, .2);
  // Record full horizontal passes, ignoring A* connectors and short fragments.
  std::vector<std::pair<int, bool>> passes;
  for (size_t i = 0; i + 1 < route.size();) {
    size_t j = i;
    const int row = route[i] / w;
    int lo = route[i] % w, hi = lo;
    while (j + 1 < route.size() && route[j + 1] / w == row) {
      ++j;lo = std::min(lo, route[j] % w);hi = std::max(hi, route[j] % w);
    }
    if (row >= 19 && row <= 44) {
      if (lo <= 55 && hi >= 70) {passes.emplace_back(row, true);}
      else if (lo <= 10 && hi >= 25) {passes.emplace_back(row, false);}
    }
    i = std::max(i + 1, j);
  }
  std::vector<int> right_rows;
  bool entered = false, exited = false;
  for (const auto & pass : passes) {
    if (pass.second) {
      EXPECT_FALSE(exited) << "Switched sides before finishing the region";
      entered = true;right_rows.push_back(pass.first);
    } else if (entered) {exited = true;}
  }
  ASSERT_GE(right_rows.size(), 4u);
  const bool ascending = right_rows[1] > right_rows[0];
  for (size_t i = 1; i < right_rows.size(); ++i) {
    EXPECT_EQ(right_rows[i] > right_rows[i - 1], ascending);
    EXPECT_NE(right_rows[i], right_rows[i - 1]);
  }
}

TEST(Coverage, YellowInflationIsTraversableButRedInscribedCostsAreNot)
{
  const int w = 60, h = 45;
  auto costs = room(w, h);
  // A yellow band beyond the footprint clearance, then a red barrier with a door.
  for (int y = 1; y < h - 1; ++y) {
    for (int x = 1; x <= 9; ++x) {costs[y * w + x] = 252;}
    if (y < 28 || y > 37) {costs[y * w + 30] = 253;}
  }
  CoverageGrid grid(w, h, .1, costs, .35);
  EXPECT_TRUE(grid.free(20 * w + 6));
  EXPECT_FALSE(grid.free(20 * w + 30));
  const auto route = grid.coverageRoute(20 * w + 15, .5, true, {}, {}, true);
  checkRoute(grid, route, costs, .35);
  EXPECT_TRUE(std::any_of(route.begin(), route.end(), [&](int c) {return costs[c] == 252;}));
  for (int c : route) {EXPECT_LT(costs[c], 253);}
}

TEST(Coverage, TransitUsesEstablishedLaneWithoutZigzaggingAcrossOpenRoom)
{
  const int w = 60, h = 45;
  auto costs = room(w, h);
  CoverageGrid grid(w, h, .1, costs, .2);
  std::vector<uint8_t> lanes(w * h, 0);
  const int start = 12 * w + 12, goal = 30 * w + 42;
  for (int x = 12; x <= 42; ++x) {lanes[12 * w + x] = 1;}
  for (int y = 12; y <= 30; ++y) {lanes[y * w + 42] = 1;}
  const auto path = grid.transitPath(start, goal, lanes, start - 1, goal + w);
  checkRoute(grid, path, costs, .2);
  int turns = 0, previous_direction = 0;
  for (size_t i = 1; i < path.size(); ++i) {
    EXPECT_TRUE(lanes[path[i]]);
    const int direction = path[i] - path[i - 1];
    if (i > 1 && direction != previous_direction) {++turns;}
    previous_direction = direction;
  }
  EXPECT_EQ(turns, 1);
}

TEST(Coverage, TransitDoesNotTakeLongPreferredLaneDetourAndHonorsRedBarrier)
{
  const int w = 60, h = 45;
  auto costs = room(w, h);
  for (int y = 8; y < 30; ++y) {costs[y * w + 30] = 253;}
  CoverageGrid grid(w, h, .1, costs, .2);
  std::vector<uint8_t> lanes(w * h, 0);
  for (int x = 5; x <= 50; ++x) {lanes[38 * w + x] = 1;}
  const int start = 20 * w + 20, goal = 20 * w + 40;
  const auto path = grid.transitPath(start, goal, lanes);
  const auto shortest = grid.shortestPath(start, goal);
  checkRoute(grid, path, costs, .2);
  const auto length = [=](const std::vector<int> & cells) {
      double d = 0;
      for (size_t i = 1; i < cells.size(); ++i) {
        d += std::hypot(cells[i] % w - cells[i - 1] % w,
          cells[i] / w - cells[i - 1] / w) * .1;
      }
      return d;
    };
  EXPECT_LE(length(path), 1.5 * length(shortest) + .30 + 1e-9);
  for (int c : path) {EXPECT_LT(costs[c], 253);}
  EXPECT_THROW(grid.transitPath(start, goal, {}), std::invalid_argument);
}

TEST(Coverage, CornerEntranceFinishesOppositeEndOnSameSide)
{
  const int w = 48, h = 34;
  const auto costs = room(w, h);
  CoverageGrid grid(w, h, .1, costs, .2);
  for (bool horizontal : {true, false}) {
    const auto rowOf = [&](int c) {return horizontal ? c / w : c % w;};
    const auto colOf = [&](int c) {return horizontal ? c % w : c / w;};
    int lo = 1000, hi = -1, left = 1000, right = -1;
    for (int c = 0; c < w * h; ++c) {
      if (!grid.free(c)) {continue;}
      lo = std::min(lo, rowOf(c));hi = std::max(hi, rowOf(c));
      left = std::min(left, colOf(c));right = std::max(right, colOf(c));
    }
    const int start = horizontal ? hi * w + left : left * w + hi;
    const auto route = grid.coverageRoute(start, .5, horizontal);
    checkRoute(grid, route, costs, .2);
    EXPECT_EQ(rowOf(route.back()), lo);
    EXPECT_EQ(colOf(route.back()), left);
    // Complete full alternating passes while progressing from top to bottom.
    // No row reversal or excursion outside the pocket is allowed.
    int previous_row = hi, passes = 0;
    bool toward_right = true;
    for (size_t i = 0; i < route.size();) {
      size_t j = i;
      while (j + 1 < route.size() && rowOf(route[j + 1]) == rowOf(route[i])) {++j;}
      EXPECT_LE(rowOf(route[i]), previous_row);
      previous_row = rowOf(route[i]);
      if (std::abs(colOf(route[j]) - colOf(route[i])) == right - left) {
        EXPECT_EQ(colOf(route[i]), toward_right ? left : right);
        EXPECT_EQ(colOf(route[j]), toward_right ? right : left);
        toward_right = !toward_right;++passes;
      }
      i = j + 1;
    }
    EXPECT_GE(passes, 4);
    EXPECT_EQ(passes % 2, 0);
  }
}

TEST(Coverage, TemporaryObstacleDefersAndRestoresUncleanedTargets)
{
  const int w = 60, h = 40;
  auto costs = room(w, h);
  const int start = 10 * w + 6;
  std::vector<int> remaining;
  for (int x = 6; x <= 50; ++x) {remaining.push_back(10 * w + x);}
  for (int y = 5; y <= 15; ++y) {
    for (int x = 26; x <= 30; ++x) {costs[y * w + x] = 254;}
  }
  CoverageGrid obstructed(w, h, .1, costs, .2);
  std::vector<int> deferred;
  const auto repaired = obstructed.repairRoute(start, remaining, {}, &deferred);
  checkRoute(obstructed, repaired, costs, .2);
  ASSERT_FALSE(deferred.empty());
  for (int c : remaining) {
    EXPECT_TRUE(std::find(repaired.begin(), repaired.end(), c) != repaired.end() ||
      std::find(deferred.begin(), deferred.end(), c) != deferred.end());
  }
  const auto clear_costs = room(w, h);
  CoverageGrid cleared(w, h, .1, clear_costs, .2);
  std::vector<int> still_blocked;
  const auto restored = cleared.repairRoute(repaired.back(), deferred, {}, &still_blocked);
  checkRoute(cleared, restored, clear_costs, .2);
  EXPECT_TRUE(still_blocked.empty());
  for (int c : deferred) {
    EXPECT_NE(std::find(restored.begin(), restored.end(), c), restored.end());
  }
}

TEST(Coverage, ClosedDoorDefersRoomUntilDoorReopens)
{
  const int w = 60, h = 40;
  auto costs = room(w, h);
  for (int y = 1; y < h - 1; ++y) {costs[y * w + 30] = 254;}
  CoverageGrid closed(w, h, .1, costs, .2);
  const int start = 20 * w + 10;
  const std::vector<int> tasks{start, 20 * w + 20, 20 * w + 40, 20 * w + 45};
  std::vector<int> deferred;
  const auto feasible = closed.repairRoute(start, tasks, {}, &deferred);
  checkRoute(closed, feasible, costs, .2);
  EXPECT_EQ(feasible.back(), tasks[1]);
  ASSERT_EQ(deferred, std::vector<int>({tasks[2], tasks[3]}));
  for (int y = 12; y <= 28; ++y) {costs[y * w + 30] = 0;}
  CoverageGrid open(w, h, .1, costs, .2);
  std::vector<int> pending;
  const auto restored = open.repairRoute(feasible.back(), deferred, {}, &pending);
  checkRoute(open, restored, costs, .2);
  EXPECT_TRUE(pending.empty());
  EXPECT_EQ(restored.back(), tasks.back());
}

TEST(Coverage, CardinalAndMiddleEntriesContinueInwardAndRetainWholePocket)
{
  const int w = 48, h = 34;
  const auto costs = room(w, h);
  CoverageGrid grid(w, h, .1, costs, .2);
  struct Entry {int x, y;double yaw;};
  const double pi = std::acos(-1.0);
  const std::vector<Entry> entries{{4, 17, 0}, {43, 17, pi},
    {24, 4, pi / 2}, {24, 29, -pi / 2},
    {24, 17, 0}, {24, 17, pi}, {24, 17, pi / 2}, {24, 17, -pi / 2},
    {24, 17, .4}, {24, 17, 2.7}, {24, 17, 1.2}, {24, 17, -1.9}};
  for (const auto & e : entries) {
    SCOPED_TRACE(::testing::Message() << "entry " << e.x << ',' << e.y << " yaw " << e.yaw);
    const bool horizontal = std::abs(std::cos(e.yaw)) >= std::abs(std::sin(e.yaw));
    const int start = e.y * w + e.x;
    const auto route = grid.coverageRoute(start, .5, horizontal, {}, {}, false, e.yaw);
    checkRoute(grid, route, costs, .2);
    ASSERT_GT(route.size(), 1u);
    EXPECT_EQ(route.front(), start);
    EXPECT_GT((route[1] % w - e.x) * std::cos(e.yaw) +
      (route[1] / w - e.y) * std::sin(e.yaw), .7);
    // Independently rasterize a 0.5m cleaning width along the full path. Entry
    // from a middle side or the interior must not discard either half-room.
    for (int c = 0; c < w * h; ++c) {
      if (!grid.free(c)) {continue;}
      double nearest = 1e9;
      for (int p : route) {
        nearest = std::min(nearest, .1 * std::hypot(c % w - p % w, c / w - p / w));
      }
      EXPECT_LE(nearest, .25 + 1e-9) << "Uncleaned free center " << c;
    }
  }
}

TEST(Coverage, DirectionAwareEntriesRemainSafeAcrossObstacleBranches)
{
  const int w = 64, h = 48;
  auto costs = room(w, h);
  for (int y = 16; y <= 30; ++y) {
    for (int x = 26; x <= 37; ++x) {costs[y * w + x] = 254;}
  }
  CoverageGrid grid(w, h, .1, costs, .2);
  const double pi = std::acos(-1.0);
  for (double yaw : {0.0, pi / 2, pi, -pi / 2}) {
    const bool horizontal = std::abs(std::cos(yaw)) >= std::abs(std::sin(yaw));
    const int start = horizontal ? 23 * w + (yaw == 0 ? 4 : w - 5) :
      (yaw > 0 ? 4 : h - 5) * w + 15;
    const auto route = grid.coverageRoute(start, .5, horizontal, {}, {}, false, yaw);
    checkRoute(grid, route, costs, .2);
    const std::set<int> visited(route.begin(), route.end());
    // Original spaced scan targets must survive entry splitting and region
    // transitions on all four sides of the island.
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        const int c = y * w + x;
        const int row = horizontal ? y : x;
        if (grid.free(c) && (row - 4) % 5 == 0) {EXPECT_TRUE(visited.count(c)) << c;}
      }
    }
  }
}

TEST(GlobalSnake, BlockedLaneResumesBeforeAdvancingToNextLane)
{
  const int w = 64, h = 64;
  auto costs = room(w, h);
  for (int y = 25; y <= 35; ++y) {
    for (int x = 25; x <= 35; ++x) {costs[y * w + x] = 254;}
  }
  CoverageGrid grid(w, h, 0.1, costs, 0.2);
  const int start = 8 * w + 30;
  const auto route = grid.globalSnakeRoute(start, 0.5, false, {}, {}, std::acos(-1.0) / 2);
  checkRoute(grid, route, costs, 0.2);
  int below = 24, above = 36;
  while (!grid.free(below * w + 30)) {--below;}
  while (!grid.free(above * w + 30)) {++above;}
  const auto from = std::find(route.begin(), route.end(), below * w + 30);
  ASSERT_NE(from, route.end());
  const auto rejoin = std::find(from, route.end(), above * w + 30);
  ASSERT_NE(rejoin, route.end());
  int turns = 0, previous = -1;
  for (auto it = from + 1; it <= rejoin; ++it) {
    const int dx = *it % w - *(it - 1) % w, dy = *it / w - *(it - 1) / w;
    ASSERT_EQ(std::abs(dx) + std::abs(dy), 1);
    const int heading = dx ? (dx > 0 ? 0 : 2) : (dy > 0 ? 1 : 3);
    if (previous >= 0 && previous != heading) {++turns;}
    previous = heading;
  }
  EXPECT_EQ(turns, 2);  // sideways, forward past obstacle, back onto original lane
  ASSERT_NE(rejoin + 1, route.end());
  EXPECT_EQ(*(rejoin + 1), (above + 1) * w + 30);
}

TEST(GlobalSnake, BothAxesRetainRegularTargetsAndSafeEdgesAroundMultipleObstacles)
{
  const int w = 68, h = 60;
  auto costs = room(w, h);
  for (int y = 16; y <= 27; ++y) {
    for (int x = 19; x <= 27; ++x) {costs[y * w + x] = 254;}
  }
  for (int y = 35; y <= 45; ++y) {
    for (int x = 41; x <= 53; ++x) {costs[y * w + x] = 254;}
  }
  CoverageGrid grid(w, h, 0.1, costs, 0.2);
  const int start = 7 * w + 8;
  for (bool horizontal : {false, true}) {
    const auto route = grid.globalSnakeRoute(start, 0.5, horizontal);
    checkRoute(grid, route, costs, 0.2);
    const std::set<int> visited(route.begin(), route.end());
    int lo = 10000, hi = -1;
    for (int c = 0; c < w * h; ++c) {
      if (grid.free(c)) {const int r = horizontal ? c / w : c % w;lo = std::min(lo, r);hi = std::max(hi, r);}
    }
    const int initial = horizontal ? start / w : start % w;
    for (int c = 0; c < w * h; ++c) {
      const int r = horizontal ? c / w : c % w;
      if (grid.free(c) && (r == lo || r == hi || r == initial)) {
        EXPECT_EQ(visited.count(c), 1u) << c;
      }
    }
  }
}

TEST(GlobalSnake, EmptyRoomKeepsLongLanesWithoutInsertedInteriorRows)
{
  const int w = 60, h = 48;
  auto costs = room(w, h);
  CoverageGrid grid(w, h, 0.1, costs, 0.2);
  const int start = 8 * w + 8;
  const auto route = grid.globalSnakeRoute(start, 0.5, false, {}, {}, std::acos(-1.0) / 2);
  ASSERT_GT(route.size(), 20u);
  for (size_t i = 0; i < 20; ++i) {EXPECT_EQ(route[i], start + static_cast<int>(i) * w);}
  // Long legs stay evenly spaced: neither a coverage gap nor a near-duplicate
  // wall pass is introduced by the starting cross-section.
  std::set<int> columns;
  for (size_t i = 1; i < route.size(); ++i) {
    if (route[i] % w == route[i - 1] % w) {columns.insert(route[i] % w);}
  }
  ASSERT_GT(columns.size(), 2u);
  for (auto it = std::next(columns.begin()); it != columns.end(); ++it) {
    const int gap = *it - *std::prev(it);
    EXPECT_GE(gap, 3);EXPECT_LE(gap, 5);
  }
  for (int c = 0; c < w * h; ++c) {
    if (!grid.free(c)) {continue;}
    double nearest = std::numeric_limits<double>::infinity();
    for (int p : route) {
      nearest = std::min(nearest, std::hypot(c % w - p % w, c / w - p / w) * .1);
    }
    EXPECT_LE(nearest, .25 + 1e-9);
  }
}

TEST(GlobalSnake, InvalidInputsAndCoveredTasks)
{
  auto costs = room(24, 24);
  CoverageGrid grid(24, 24, 0.1, costs, 0.1);
  const int start = 8 * 24 + 8;
  EXPECT_THROW(grid.globalSnakeRoute(start, 0.0, false), std::invalid_argument);
  EXPECT_THROW(grid.globalSnakeRoute(start, 0.5, false, {0}), std::invalid_argument);
  EXPECT_TRUE(grid.globalSnakeRoute(0, 0.5, false).empty());
  const auto done = grid.globalSnakeRoute(start, 0.5, false, std::vector<uint8_t>(24 * 24, 1));
  ASSERT_EQ(done.size(), 1u);EXPECT_EQ(done.front(), start);
}

TEST(GlobalSnake, CornerStartAlternatesNextLaneWithoutReturningDownTheFirst)
{
  const int w = 40, h = 40;
  auto costs = room(w, h);
  CoverageGrid grid(w, h, .1, costs, .1);
  int start = -1;
  for (int c = 0; c < w * h; ++c) {if (grid.free(c)) {start = c;break;}}
  ASSERT_GE(start, 0);
  const auto route = grid.globalSnakeRoute(start, .5, false, {}, {}, std::acos(-1.0) / 2);
  int top = start;
  while (grid.free(top + w)) {top += w;}
  auto it = std::find(route.begin(), route.end(), top);
  ASSERT_NE(it, route.end());
  while (it + 1 != route.end() && *(it + 1) / w == *it / w) {++it;}
  ASSERT_NE(it + 1, route.end());
  EXPECT_GT(*it % w, start % w);
  EXPECT_EQ(*(it + 1), *it - w);
}

TEST(GlobalSnake, UnevenLaneEndsUseNearestSafeCrossSectionOnBothAxes)
{
  const int w = 40, h = 50;
  auto original = room(w, h);
  for (int y = 35; y < h; ++y) {original[y * w + 6] = 254;}
  for (bool horizontal : {false, true}) {
    const int width = horizontal ? h : w, height = horizontal ? w : h;
    std::vector<uint8_t> costs(width * height);
    const auto at = [&](int x, int y) {return horizontal ? x * width + y : y * width + x;};
    const auto row = [&](int c) {return horizontal ? c / width : c % width;};
    const auto col = [&](int c) {return horizontal ? c % width : c / width;};
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {costs[at(x, y)] = original[y * w + x];}
    }
    CoverageGrid grid(width, height, .1, costs, .1);
    int start = at(3, 3), top = start;
    ASSERT_TRUE(grid.free(start));
    while (grid.free(top + (horizontal ? 1 : width))) {top += horizontal ? 1 : width;}
    const auto route = grid.globalSnakeRoute(start, .8, horizontal, {}, {},
      horizontal ? 0.0 : std::acos(-1.0) / 2);
    checkRoute(grid, route, costs, .1);
    const auto from = std::find(route.begin(), route.end(), top);
    ASSERT_NE(from, route.end());
    // The next regular lane is x=9; both endpoints lie above the notch.
    const auto to = std::find(from, route.end(), at(9, col(top)));
    ASSERT_NE(to, route.end());
    int nearest = col(top);
    for (;; --nearest) {
      bool clear = true;
      for (int x = 3; x <= 9; ++x) {clear = clear && grid.free(at(x, nearest));}
      if (clear) {break;}
      ASSERT_GT(nearest, 3);
    }
    EXPECT_EQ(to - from, 6 + 2 * (col(top) - nearest));
    for (auto it = from; it <= to; ++it) {
      EXPECT_GE(col(*it), nearest);
      EXPECT_GE(row(*it), 3);EXPECT_LE(row(*it), 9);
      if (it != from) {
        EXPECT_EQ(std::abs(*it % width - *(it - 1) % width) +
          std::abs(*it / width - *(it - 1) / width), 1);
      }
    }
    const std::set<int> visited(route.begin(), route.end());
    for (int y = 3; y < h; ++y) {
      for (int x : {3, 9, 36}) {
        if (grid.free(at(x, y))) {EXPECT_EQ(visited.count(at(x, y)), 1u);}
      }
    }
  }
}

TEST(GlobalSnake, ShortSidePocketDoesNotForceLongEntryLaneRetracing)
{
  const int w = 40, h = 50;
  auto costs = room(w, h);
  for (int y = 1; y < 35; ++y) {
    for (int x = 1; x < 12; ++x) {costs[y * w + x] = 254;}
  }
  CoverageGrid grid(w, h, .1, costs, .1);
  const int start = 40 * w + 15;
  const auto route = grid.globalSnakeRoute(start, .6, false, {}, {}, -std::acos(-1.0) / 2);
  checkRoute(grid, route, costs, .1);
  std::set<std::pair<int, int>> edges;
  int repeated = 0;
  for (size_t i = 1; i < route.size(); ++i) {
    const auto edge = std::minmax(route[i - 1], route[i]);
    if (!edges.insert(edge).second) {++repeated;}
  }
  // The short left pocket can be covered at the end, rather than returning
  // almost the full height of the entry lane to reach it first.
  EXPECT_LT(repeated, 20);
  const std::set<int> visited(route.begin(), route.end());
  for (int c = 0; c < w * h; ++c) {
    if (grid.free(c) && (c % w == 3 || c % w == 15 || c % w == 36)) {
      EXPECT_EQ(visited.count(c), 1u);
    }
  }
}
