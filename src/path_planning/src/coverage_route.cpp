#include "path_planning/coverage_grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace snake_planner
{
std::vector<int> CoverageGrid::coverageRoute(int start, double spacing, bool horizontal,
  const std::vector<uint8_t> & covered, const Check & check, bool boundary_pass,
  double entry_yaw) const
{
  if (!std::isfinite(spacing) || spacing <= 0 ||
    (!covered.empty() && covered.size() != blocked_.size()))
  {
    throw std::invalid_argument("Invalid scan spacing or coverage mask");
  }
  if (!free(start)) {return {};}
  const auto rowOf = [&](int cell) {return horizontal ? cell / width_ : cell % width_;};
  const auto colOf = [&](int cell) {return horizontal ? cell % width_ : cell / width_;};
  const auto cellAt = [&](int row, int col) {return horizontal ? row * width_ + col : col * width_ + row;};
  std::vector<uint8_t> reachable(blocked_.size(), 0);
  std::vector<int> queue{start};
  reachable[start] = 1;
  int min_row = rowOf(start), max_row = min_row;
  for (size_t i = 0; i < queue.size(); ++i) {
    if ((i % 256) == 0 && check) {check();}
    const int current = queue[i], x = current % width_, y = current / width_;
    min_row = std::min(min_row, rowOf(current));max_row = std::max(max_row, rowOf(current));
    for (const auto & d : std::vector<std::pair<int, int>>{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}) {
      const int nx = x + d.first, ny = y + d.second;
      if (nx < 0 || nx >= width_ || ny < 0 || ny >= height_) {continue;}
      const int next = ny * width_ + nx;
      if (free(next) && !reachable[next]) {reachable[next] = 1;queue.push_back(next);}
    }
  }
  using Strip = std::vector<int>;
  using Region = std::vector<Strip>;
  struct Run {int lo, hi, region;};
  std::vector<Region> regions;
  std::vector<int> region_of(blocked_.size(), -1);
  std::vector<Strip> fallback;
  std::vector<Run> previous;
  const int stride = std::max(1, static_cast<int>(std::floor(spacing / resolution_)));
  const int length = horizontal ? width_ : height_;
  const auto unvisited = [&](int c) {return covered.empty() || !covered[c];};
  const auto splitRun = [&](int row, int lo, int hi, Region & strips) {
      Strip strip;
      for (int col = lo; col <= hi + 1; ++col) {
        const int c = col <= hi ? cellAt(row, col) : -1;
        if (c >= 0 && unvisited(c)) {strip.push_back(c);}
        else if (!strip.empty()) {strips.push_back(std::move(strip));strip.clear();}
      }
    };
  // Detect splits and merges at EVERY map row, not just the spaced scan rows.
  // A region continues only through a one-to-one overlap. Finish its monotonic
  // sweep before crossing an obstacle branch into a different region.
  for (int row = min_row; row <= max_row; ++row) {
    if (check) {check();}
    std::vector<Run> runs;
    int lo = -1;
    for (int col = 0; col <= length; ++col) {
      if (col < length && reachable[cellAt(row, col)]) {if (lo < 0) {lo = col;}}
      else if (lo >= 0) {runs.push_back({lo, col - 1, -1});lo = -1;}
    }
    std::vector<std::vector<size_t>> parents(runs.size());
    std::vector<int> children(previous.size(), 0);
    for (size_t i = 0; i < runs.size(); ++i) {
      for (size_t j = 0; j < previous.size(); ++j) {
        if (std::max(runs[i].lo, previous[j].lo) <= std::min(runs[i].hi, previous[j].hi)) {
          parents[i].push_back(j);++children[j];
        }
      }
    }
    for (size_t i = 0; i < runs.size(); ++i) {
      auto & run = runs[i];
      if (parents[i].size() == 1 && children[parents[i][0]] == 1) {
        run.region = previous[parents[i][0]].region;
      } else {
        run.region = regions.size();regions.emplace_back();fallback.emplace_back();
      }
      for (int col = run.lo; col <= run.hi; ++col) {
        region_of[cellAt(row, col)] = run.region;
      }
      auto & sample = fallback[run.region];
      if (static_cast<int>(sample.size()) < run.hi - run.lo + 1) {
        sample.clear();
        for (int col = run.lo; col <= run.hi; ++col) {sample.push_back(cellAt(row, col));}
      }
      if ((row - min_row) % stride == 0 || row == max_row) {
        splitRun(row, run.lo, run.hi, regions[run.region]);
      }
    }
    previous = std::move(runs);
  }
  // Small regions between spaced rows still need a scan task of their own.
  for (size_t i = 0; i < regions.size(); ++i) {
    if (regions[i].empty() && !fallback[i].empty()) {
      const auto & s = fallback[i];
      splitRun(rowOf(s.front()), colOf(s.front()), colOf(s.back()), regions[i]);
    }
  }
  // Start on the actual entry cross-section instead of first moving sideways
  // to a globally phased scanline. Keep existing rows, so coverage gaps cannot grow.
  if (std::isfinite(entry_yaw)) {
    const int id = region_of[start], row = rowOf(start);
    auto & strips = regions[id];
    const bool sampled = std::any_of(strips.begin(), strips.end(), [&](const Strip & s) {
      return rowOf(s.front()) == row;
    });
    if (!sampled) {
      int lo = colOf(start), hi = lo;
      while (lo > 0 && region_of[cellAt(row, lo - 1)] == id) {--lo;}
      while (hi + 1 < length && region_of[cellAt(row, hi + 1)] == id) {++hi;}
      splitRun(row, lo, hi, strips);
    }
  }
  // An even number of passes exits on the entry side. Add one intermediate
  // scan when needed, never increase spacing or drop an existing scan row.
  for (size_t i = 0; i < regions.size(); ++i) {
    auto & strips = regions[i];
    std::vector<int> rows;
    for (const auto & strip : strips) {rows.push_back(rowOf(strip.front()));}
    std::sort(rows.begin(), rows.end());
    rows.erase(std::unique(rows.begin(), rows.end()), rows.end());
    if (rows.size() < 3 || rows.size() % 2 == 0) {continue;}
    int gap = 1, extra = -1;
    for (size_t j = 1; j < rows.size(); ++j) {
      if (rows[j] - rows[j - 1] > gap) {
        gap = rows[j] - rows[j - 1];extra = (rows[j] + rows[j - 1]) / 2;
      }
    }
    if (extra < 0) {continue;}
    int lo = -1;
    for (int col = 0; col <= length; ++col) {
      if (col < length && region_of[cellAt(extra, col)] == static_cast<int>(i)) {
        if (lo < 0) {lo = col;}
      } else if (lo >= 0) {splitRun(extra, lo, col - 1, strips);lo = -1;}
    }
  }
  regions.erase(std::remove_if(regions.begin(), regions.end(),
    [](const Region & r) {return r.empty();}), regions.end());
  std::vector<int> route{start};
  std::vector<uint8_t> lanes = covered.empty() ? std::vector<uint8_t>(blocked_.size(), 0) : covered;
  lanes[start] = 1;
  const auto append = [&](const Strip & segment, const CoverageGrid * local = nullptr) {
      if (segment.empty()) {return;}
      auto connector = (local ? *local : *this).transitPath(route.back(), segment.front(), lanes,
        route.size() > 1 ? route[route.size() - 2] : -1,
        segment.size() > 1 ? segment[1] : -1, check);
      if (connector.empty()) {throw std::runtime_error("Reachable scan has no connector");}
      route.insert(route.end(), connector.begin() + 1, connector.end());
      route.insert(route.end(), segment.begin() + 1, segment.end());
      for (int c : connector) {lanes[c] = 1;}
      for (int c : segment) {lanes[c] = 1;}
    };
  const auto pathLength = [&](const Strip & path) {
      double distance = 0;
      for (size_t i = 1; i < path.size(); ++i) {
        distance += std::hypot(path[i] % width_ - path[i - 1] % width_,
          path[i] / width_ - path[i - 1] / width_);
      }
      return distance;
    };
  const auto order = [&](Region & r) {
      std::sort(r.begin(), r.end(), [&](const Strip & a, const Strip & b) {
        return std::make_pair(rowOf(a.front()), colOf(a.front())) <
               std::make_pair(rowOf(b.front()), colOf(b.front()));
      });
    };
  // Sweep complete rows in order, alternating travel direction. Covered gaps
  // may split a row, but do not turn each fragment into a separate greedy task.
  const auto sweep = [&](Region r, bool descending, bool reverse) {
      order(r);
      // Keep successive passes within the same obstacle-bounded region. Use
      // its full free geometry, including already cleaned strips, for turns.
      const int id = region_of[r.front().front()];
      CoverageGrid local = *this;
      for (size_t c = 0; c < region_of.size(); ++c) {
        if (region_of[c] != id) {local.blocked_[c] = 1;}
      }
      bool entered = region_of[route.back()] == id;
      while (!r.empty()) {
        if (check) {check();}
        const int row = rowOf(descending ? r.back().front() : r.front().front());
        Region row_strips;
        for (auto it = r.begin(); it != r.end();) {
          if (rowOf(it->front()) == row) {row_strips.push_back(std::move(*it));it = r.erase(it);}
          else {++it;}
        }
        if (reverse) {std::reverse(row_strips.begin(), row_strips.end());}
        for (auto & strip : row_strips) {
          if (reverse) {std::reverse(strip.begin(), strip.end());}
          append(strip, entered ? &local : nullptr);
          entered = true;
        }
        reverse = !reverse;
      }
    };
  const auto enterRegion = [&](Region first_region, size_t strip_index, size_t split,
      double incoming_yaw) {
    // At an end-row entrance, sweep the complete row inward. Starting with a
    // zero-length outward half-row would invert the entire local snake.
    const auto original = first_region[strip_index];
    const int first_row = rowOf(first_region.front().front());
    const int last_row = rowOf(first_region.back().front());
    const int entry_row = rowOf(original.front());
    if ((entry_row == first_row || entry_row == last_row) &&
      std::min(split, original.size() - 1 - split) <= static_cast<size_t>(stride / 2))
    {
      sweep(std::move(first_region), entry_row == last_row,
        split > (original.size() - 1) / 2.0);
    } else {
      const int row = rowOf(original.front());
      Region lower, upper, same;
      for (size_t i = 0; i < first_region.size(); ++i) {
        if (i == strip_index) {continue;}
        auto & s = first_region[i];
        if (rowOf(s.front()) < row) {lower.push_back(std::move(s));}
        else if (rowOf(s.front()) > row) {upper.push_back(std::move(s));}
        else {same.push_back(std::move(s));}
      }
      const bool descending = lower.size() > upper.size();
      const double along = horizontal ? std::cos(incoming_yaw) : std::sin(incoming_yaw);
      // Continue into the region along the incoming heading when there is room;
      // at a boundary, turn inward rather than generating a zero-length pass.
      const bool prefer_reverse = std::isfinite(incoming_yaw) && std::abs(along) > 1e-6 ?
        along < 0 : split < (original.size() - 1) / 2.0;
      const bool reverse = prefer_reverse ? split > 0 : split + 1 >= original.size();
      Strip initial, remainder;
      if (reverse) {
        initial.assign(original.begin(), original.begin() + split + 1);
        std::reverse(initial.begin(), initial.end());
        if (split + 1 < original.size()) {remainder.assign(original.begin() + split, original.end());}
      } else {
        initial.assign(original.begin() + split, original.end());
        if (split) {remainder.assign(original.begin(), original.begin() + split + 1);}
      }
      CoverageGrid entry_grid = *this;
      const int entry_id = region_of[original.front()];
      for (size_t c = 0; c < region_of.size(); ++c) {
        if (region_of[c] != entry_id) {entry_grid.blocked_[c] = 1;}
      }
      append(initial, region_of[route.back()] == entry_id ? &entry_grid : nullptr);
      Region continuation = descending ? std::move(lower) : std::move(upper);
      Region deferred = descending ? std::move(upper) : std::move(lower);
      for (auto & s : same) {deferred.push_back(std::move(s));}
      if (!remainder.empty()) {deferred.push_back(std::move(remainder));}
      if (!continuation.empty()) {sweep(std::move(continuation), descending, !reverse);}
      // Finish the other half of this same region before selecting another one.
      if (!deferred.empty()) {
        const bool down = rowOf(route.back()) > rowOf(deferred.front().front());
        const bool rev = colOf(route.back()) > colOf(deferred.front().front());
        sweep(std::move(deferred), down, rev);
      }
    }
    };
  if (!regions.empty()) {
    // Start locally inside the nearest strip. Defer its other half with the
    // opposite half-region, avoiding an immediate reversal along the same row.
    size_t first = 0, strip_index = 0, split = 0;
    double best = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < regions.size(); ++i) {
      order(regions[i]);
      for (size_t j = 0; j < regions[i].size(); ++j) {
        for (size_t k = 0; k < regions[i][j].size(); ++k) {
          const int c = regions[i][j][k];
          const double d = std::hypot(c % width_ - start % width_, c / width_ - start / width_);
          // A nearby strip through a wall is not the entry region. Prefer the
          // region containing the robot while it still has unfinished work.
          const bool same = region_of[c] == region_of[start];
          const double score = d + (same ? 0.0 : blocked_.size());
          if (score < best) {best = score;first = i;strip_index = j;split = k;}
        }
      }
    }
    auto first_region = std::move(regions[first]);regions.erase(regions.begin() + first);
    enterRegion(std::move(first_region), strip_index, split, entry_yaw);
  }
  while (!regions.empty()) {
    if (check) {check();}
    if (std::isfinite(entry_yaw)) {
      // Later pockets can also be entered through the middle of a side. Compare
      // endpoints and the nearest point on every strip, rather than four corners.
      size_t selected = 0, selected_strip = 0, selected_split = 0;
      double best = std::numeric_limits<double>::infinity();
      Strip selected_link;
      for (size_t i = 0; i < regions.size(); ++i) {
        order(regions[i]);
        for (size_t j = 0; j < regions[i].size(); ++j) {
          const auto & strip = regions[i][j];
          const int projection = std::clamp(colOf(route.back()) - colOf(strip.front()),
            0, static_cast<int>(strip.size()) - 1);
          for (size_t k : {size_t{0}, static_cast<size_t>(projection), strip.size() - 1}) {
            const int c = strip[k], current = route.back();
            if (std::hypot(c % width_ - current % width_, c / width_ - current / width_) > best) {continue;}
            const auto link = transitPath(current, c, lanes,
              route.size() > 1 ? route[route.size() - 2] : -1, -1, check);
            const double distance = link.empty() ? std::numeric_limits<double>::infinity() : pathLength(link);
            if (distance < best) {
              best = distance;selected = i;selected_strip = j;selected_split = k;selected_link = link;
            }
          }
        }
      }
      if (selected_link.empty()) {throw std::runtime_error("Reachable region has no entry");}
      route.insert(route.end(), selected_link.begin() + 1, selected_link.end());
      for (int c : selected_link) {lanes[c] = 1;}
      double incoming_yaw = entry_yaw;
      if (route.size() > 1) {
        const int a = route[route.size() - 2], b = route.back();
        incoming_yaw = std::atan2(b / width_ - a / width_, b % width_ - a % width_);
      }
      auto region = std::move(regions[selected]);regions.erase(regions.begin() + selected);
      enterRegion(std::move(region), selected_strip, selected_split, incoming_yaw);
      continue;
    }
    // Compare real collision-checked connector lengths, not straight-line
    // distance through a wall. Euclidean distance is only a search lower bound.
    size_t selected = 0;bool descending = false, reverse = false;
    double best = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < regions.size(); ++i) {
      order(regions[i]);
      for (bool down : {false, true}) {
        const int row = rowOf(down ? regions[i].back().front() : regions[i].front().front());
        const Strip * left = nullptr, * right = nullptr;
        for (const auto & s : regions[i]) {
          if (rowOf(s.front()) == row) {if (!left) {left = &s;}right = &s;}
        }
        for (bool rev : {false, true}) {
          const int c = rev ? right->back() : left->front();
          const int current = route.back();
          if (std::hypot(c % width_ - current % width_, c / width_ - current / width_) > best) {continue;}
          const Strip & entry_strip = rev ? *right : *left;
          const int outgoing = entry_strip.size() > 1 ?
            (rev ? entry_strip[entry_strip.size() - 2] : entry_strip[1]) : -1;
          const auto link = transitPath(current, c, lanes,
            route.size() > 1 ? route[route.size() - 2] : -1, outgoing, check);
          const double distance = link.empty() ? std::numeric_limits<double>::infinity() : pathLength(link);
          if (distance < best) {best = distance;selected = i;descending = down;reverse = rev;}
        }
      }
    }
    auto region = std::move(regions[selected]);regions.erase(regions.begin() + selected);
    sweep(std::move(region), descending, reverse);
  }
  if (boundary_pass) {
    auto loops = boundaryLoops(reachable, check);
    loops.erase(std::remove_if(loops.begin(), loops.end(), [&](const Strip & loop) {
      return std::none_of(loop.begin(), loop.end(), unvisited);
    }), loops.end());
    while (!loops.empty()) {
      if (check) {check();}
      size_t selected = 0, entry = 0;
      double best = std::numeric_limits<double>::infinity();
      // Compare reachable entries on whole contours. Euclidean distance only
      // prunes candidates; it must not choose an entry across an obstacle.
      for (size_t i = 0; i < loops.size(); ++i) {
        for (size_t j = 0; j < loops[i].size(); ++j) {
          const int c = loops[i][j], current = route.back();
          const double d = std::hypot(c % width_ - current % width_, c / width_ - current / width_);
          if (d >= best) {continue;}
          const auto link = shortestPath(current, c, check);
          const double distance = link.empty() ? std::numeric_limits<double>::infinity() : pathLength(link);
          if (distance < best) {best = distance;selected = i;entry = j;}
        }
      }
      auto loop = std::move(loops[selected]);loops.erase(loops.begin() + selected);
      if (loop.size() > 1 && loop.front() == loop.back()) {loop.pop_back();}
      entry %= loop.size();
      std::rotate(loop.begin(), loop.begin() + entry, loop.end());
      if (loop.size() > 1) {loop.push_back(loop.front());}
      append(loop);
    }
  }
  return route;
}
std::vector<int> CoverageGrid::globalSnakeRoute(int start, double spacing, bool horizontal,
  const std::vector<uint8_t> & covered, const Check & check, double entry_yaw) const
{
  if (!std::isfinite(spacing) || spacing <= 0 ||
    (!covered.empty() && covered.size() != blocked_.size()))
  {
    throw std::invalid_argument("Invalid global scan spacing or coverage mask");
  }
  if (!free(start)) {return {};}
  const auto rowOf = [&](int c) {return horizontal ? c / width_ : c % width_;};
  const auto colOf = [&](int c) {return horizontal ? c % width_ : c / width_;};
  const auto cellAt = [&](int r, int c) {return horizontal ? r * width_ + c : c * width_ + r;};
  const int length = horizontal ? width_ : height_;
  const int row_count = horizontal ? height_ : width_;
  std::vector<uint8_t> reachable(blocked_.size(), 0), lanes = covered;
  if (lanes.empty()) {lanes.resize(blocked_.size(), 0);}
  std::vector<int> flood{start};reachable[start] = 1;
  int lo = rowOf(start), hi = lo;
  for (size_t i = 0; i < flood.size(); ++i) {
    if (i % 256 == 0 && check) {check();}
    const int c = flood[i], x = c % width_, y = c / width_;
    lo = std::min(lo, rowOf(c));hi = std::max(hi, rowOf(c));
    for (const auto & d : std::vector<std::pair<int, int>>{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}) {
      const int nx = x + d.first, ny = y + d.second, n = ny * width_ + nx;
      if (nx >= 0 && nx < width_ && ny >= 0 && ny < height_ && free(n) && !reachable[n]) {
        reachable[n] = 1;flood.push_back(n);
      }
    }
  }
  const int stride = std::max(1, static_cast<int>(std::floor(spacing / resolution_)));
  // Keep the starting cross-section and distribute each side evenly. Appending
  // an outer row to a fixed lattice can create an almost duplicate wall lane.
  // Every interval stays <= stride, without entry/exit parity rows.
  std::vector<int> rows{rowOf(start)};
  for (int end : {lo, hi}) {
    const int span = std::abs(end - rowOf(start));
    const int count = (span + stride - 1) / stride;
    for (int k = 1; k <= count; ++k) {
      rows.push_back(rowOf(start) + (end >= rowOf(start) ? 1 : -1) * (k * span / count));
    }
  }
  std::sort(rows.begin(), rows.end());
  rows.erase(std::unique(rows.begin(), rows.end()), rows.end());
  std::vector<int> route{start};lanes[start] = 1;
  const auto append = [&](const std::vector<int> & path) {
      if (path.empty()) {throw std::runtime_error("Global scan target has no safe connector");}
      route.insert(route.end(), path.begin() + 1, path.end());
      for (int c : path) {lanes[c] = 1;}
    };
  const auto connect = [&](int target) {
      const int current = route.back();
      auto direct = linePath(current, target);
      // Keep all unobstructed transfers orthogonal as well.
      if (rowOf(current) == rowOf(target) && !direct.empty()) {append(direct);return;}
      std::vector<int> best;
      const auto rectangle = [&](const std::vector<int> & corners) {
          std::vector<int> candidate{current};
          for (int corner : corners) {
            const auto edge = linePath(candidate.back(), corner);
            if (edge.empty()) {return;}
            candidate.insert(candidate.end(), edge.begin() + 1, edge.end());
          }
          if (best.empty() || candidate.size() < best.size()) {best = std::move(candidate);}
        };
      if (rowOf(current) == rowOf(target)) {
        // A blocked scanline is a local gap, not a new coverage region.
        // Try the nearest collision-checked rectangular bypass on either side.
        const int row = rowOf(current);
        for (int offset = 1; offset < row_count; ++offset) {
          if (check) {check();}
          for (int side : {-1, 1}) {
            const int r = row + side * offset;
            if (r < 0 || r >= row_count) {continue;}
            rectangle({cellAt(r, colOf(current)), cellAt(r, colOf(target)), target});
          }
          if (!best.empty()) {break;}
        }
      } else {
        rectangle({cellAt(rowOf(target), colOf(current)), target});
        rectangle({cellAt(rowOf(current), colOf(target)), target});
        if (best.empty()) {
          // Uneven lane ends can block both L turns. Turn through the nearest
          // shared free cross-section instead of retracing a completed lane.
          for (int col = 0; col < length; ++col) {
            if (check) {check();}
            const int steps = std::abs(colOf(current) - col) +
              std::abs(rowOf(current) - rowOf(target)) + std::abs(colOf(target) - col);
            if (!best.empty() && static_cast<size_t>(steps + 1) >= best.size()) {continue;}
            rectangle({cellAt(rowOf(current), col), cellAt(rowOf(target), col), target});
          }
        }
      }
      // Irregular obstacles may not admit a three-leg bypass. Retain the same
      // target/order and use the existing checked search as a safety fallback.
      if (best.empty()) {
        best = transitPath(current, target, lanes,
          route.size() > 1 ? route[route.size() - 2] : -1, -1, check);
      }
      append(best);
    };
  const auto targets = [&](int row, bool forward) {
      std::vector<int> cells;
      for (int k = 0; k < length; ++k) {
        const int col = forward ? k : length - 1 - k, c = cellAt(row, col);
        if (reachable[c] && (covered.empty() || !covered[c])) {cells.push_back(c);}
      }
      return cells;
    };
  bool forward;
  if (std::isfinite(entry_yaw)) {
    forward = (horizontal ? std::cos(entry_yaw) : std::sin(entry_yaw)) >= 0;
  } else {
    const auto first = targets(rowOf(start), true);
    forward = first.empty() || colOf(start) - colOf(first.front()) <= colOf(first.back()) - colOf(start);
  }
  const int initial = static_cast<int>(std::lower_bound(rows.begin(), rows.end(), rowOf(start)) - rows.begin());
  // Begin where the robot is. Sweep the forward half of this lane, finish one
  // side of the room, then return for the remaining half and other lanes.
  // A middle start necessarily has a return transfer; it does not add scans.
  const auto first = targets(rowOf(start), forward);
  std::vector<int> postponed;
  for (int c : first) {
    if ((forward && colOf(c) >= colOf(start)) || (!forward && colOf(c) <= colOf(start))) {
      connect(c);
    } else {postponed.push_back(c);}
  }
  const auto initial_route = route;
  const auto initial_lanes = lanes;
  std::vector<int> best_route;
  double best_length = std::numeric_limits<double>::infinity();
  // A nearby side can contain only a short pocket, requiring a long return
  // along the entry lane. Compare both side orders and the two directions of
  // the unswept entry half, while keeping the initial travel direction.
  const int preferred_step = rowOf(start) - lo <= hi - rowOf(start) ? -1 : 1;
  for (int step : {preferred_step, -preferred_step}) {
    for (bool reverse_postponed : {true, false}) {
      if (check) {check();}
      route = initial_route;lanes = initial_lanes;
      const auto visit = [&](const std::vector<int> & cells) {
          for (int c : cells) {if (!lanes[c]) {connect(c);}}
        };
      bool direction = forward;
      for (int i = initial + step; i >= 0 && i < static_cast<int>(rows.size()); i += step) {
        direction = !direction;
        visit(targets(rows[i], direction));
      }
      auto remainder = postponed;
      if (reverse_postponed) {std::reverse(remainder.begin(), remainder.end());}
      visit(remainder);
      if (!remainder.empty()) {direction = reverse_postponed ? !forward : forward;}
      for (int i = initial - step; i >= 0 && i < static_cast<int>(rows.size()); i -= step) {
        direction = !direction;
        visit(targets(rows[i], direction));
      }
      double distance = 0;
      for (size_t i = 1; i < route.size(); ++i) {
        distance += std::hypot(route[i] % width_ - route[i - 1] % width_,
          route[i] / width_ - route[i - 1] / width_);
      }
      if (distance < best_length) {best_length = distance;best_route = route;}
    }
  }
  route = std::move(best_route);
  return route;
}
}  // namespace snake_planner
