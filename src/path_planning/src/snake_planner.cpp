#include "path_planning/snake_planner.hpp"
#include "path_planning/coverage_grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>

#include "nav2_core/planner_exceptions.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace snake_planner
{
void SnakePlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent.lock();
  if (!node_) {throw std::runtime_error("Unable to lock parent node");}
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros->getCostmap();
  global_frame_ = costmap_ros->getGlobalFrameID();
  const auto parameter = [&](const std::string & key, auto & value) {
      const auto full_name = name + "." + key;
      if (!node_->has_parameter(full_name)) {node_->declare_parameter(full_name, value);}
      node_->get_parameter(full_name, value);
    };
  parameter("line_spacing", line_spacing_);
  parameter("safety_margin", safety_margin_);
  parameter("coverage_width", coverage_width_);
  parameter("horizontal_snake", horizontal_snake_);
  parameter("boundary_pass", boundary_pass_);
  parameter("max_index_advance", max_index_advance_);
  if (!std::isfinite(line_spacing_) || line_spacing_ <= 0 ||
    !std::isfinite(safety_margin_) || safety_margin_ < 0 ||
    !std::isfinite(coverage_width_) || coverage_width_ <= 0 ||
    line_spacing_ > coverage_width_ || max_index_advance_ < 1)
  {
    throw std::invalid_argument("Require 0 < line_spacing <= coverage_width, safety_margin >= 0, max_index_advance >= 1");
  }
  cleanup();
  RCLCPP_INFO(node_->get_logger(),
    "Obstacle-aware coverage: spacing=%.2f, extra clearance=%.2f, coverage width=%.2f",
    line_spacing_, safety_margin_, coverage_width_);
}

void SnakePlanner::cleanup()
{
  route_.clear();covered_.clear();cursor_ = 0;has_last_goal_ = false;
  has_previous_position_ = false;width_ = height_ = 0;
}
void SnakePlanner::activate() {}
void SnakePlanner::deactivate() {cleanup();}

geometry_msgs::msg::PoseStamped SnakePlanner::makePose(double x, double y, double yaw)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.stamp = node_->now();pose.header.frame_id = global_frame_;
  pose.pose.position.x = x;pose.pose.position.y = y;
  pose.pose.orientation.z = std::sin(yaw / 2.0);
  pose.pose.orientation.w = std::cos(yaw / 2.0);
  return pose;
}

nav_msgs::msg::Path SnakePlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> cancel_checker)
{
  const CoverageGrid::Check check = [&]() {
      if (cancel_checker && cancel_checker()) {
        throw nav2_core::PlannerCancelled("Coverage planning cancelled");
      }
    };
  check();
  if (start.header.frame_id != global_frame_ || goal.header.frame_id != global_frame_) {
    throw nav2_core::PlannerTFError("Coverage start and goal must be in the costmap frame");
  }
  unsigned int width, height;
  double resolution, ox, oy;
  std::vector<uint8_t> costs;
  {
    // Only hold the costmap lock for the snapshot, never for A* searches.
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
    width = costmap_->getSizeInCellsX();height = costmap_->getSizeInCellsY();
    resolution = costmap_->getResolution();ox = costmap_->getOriginX();oy = costmap_->getOriginY();
    if (!width || !height || static_cast<size_t>(width) * height > 10000000) {
      throw nav2_core::NoValidPathCouldBeFound("Empty or oversized coverage map");
    }
    costs.assign(costmap_->getCharMap(), costmap_->getCharMap() + static_cast<size_t>(width) * height);
  }
  const double sx = start.pose.position.x, sy = start.pose.position.y;
  const double gx = goal.pose.position.x, gy = goal.pose.position.y;
  if (!std::isfinite(sx) || !std::isfinite(sy) || !std::isfinite(gx) || !std::isfinite(gy) ||
    sx < ox || sy < oy || sx >= ox + width * resolution || sy >= oy + height * resolution)
  {
    throw nav2_core::StartOutsideMapBounds("Coverage start is outside the map or non-finite");
  }
  const bool geometry_changed = width != width_ || height != height_ ||
    resolution != resolution_ || ox != origin_x_ || oy != origin_y_;
  if (geometry_changed || !has_last_goal_ || std::hypot(gx - last_goal_x_, gy - last_goal_y_) > 0.1) {
    route_.clear();cursor_ = 0;covered_.assign(costs.size(), 0);has_previous_position_ = false;
    width_ = width;height_ = height;resolution_ = resolution;origin_x_ = ox;origin_y_ = oy;
    last_goal_x_ = gx;last_goal_y_ = gy;has_last_goal_ = true;
  }
  double radius = costmap_ros_->getRobotRadius();
  for (const auto & point : costmap_ros_->getRobotFootprint()) {
    radius = std::max(radius, std::hypot(point.x, point.y));
  }
  CoverageGrid grid(width, height, resolution, costs, radius + safety_margin_, check);
  const int start_cell = static_cast<int>((sy - oy) / resolution) * width +
    static_cast<int>((sx - ox) / resolution);
  int planning_start = start_cell;
  std::vector<int> escape{start_cell};
  if (!grid.free(start_cell)) {
    // The extra comfort margin is not the physical footprint. Tracking error
    // may enter that buffer while the robot is still collision-free. Allow only
    // a bounded, footprint-checked connector out; never snap through an obstacle.
    CoverageGrid transit(width, height, resolution, costs,
      radius + std::min(safety_margin_, 0.05), check);
    escape = transit.escapeTo(grid, start_cell, 1.0, check);
    if (escape.empty()) {
      throw nav2_core::StartOccupied("No collision-free escape from the robot's current clearance region");
    }
    planning_start = escape.back();
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
      "Leaving extra clearance buffer through a footprint-checked connector");
  }
  const auto position = [&](int cell) {
      return std::make_pair(ox + (cell % width + 0.5) * resolution,
        oy + (cell / width + 0.5) * resolution);
    };

  // Mark only observed robot motion, not the entire planned route, as visited.
  const double travel = has_previous_position_ ? std::hypot(sx - previous_x_, sy - previous_y_) : 0.0;
  const int samples = travel < 1.0 ? std::max(1, static_cast<int>(std::ceil(travel / resolution))) : 1;
  const int reach = static_cast<int>(std::ceil(coverage_width_ * 0.5 / resolution));
  for (int sample = 1; sample <= samples; ++sample) {
    const double t = static_cast<double>(sample) / samples;
    const double px = samples > 1 ? previous_x_ + (sx - previous_x_) * t : sx;
    const double py = samples > 1 ? previous_y_ + (sy - previous_y_) * t : sy;
    const int cx = static_cast<int>((px - ox) / resolution), cy = static_cast<int>((py - oy) / resolution);
    for (int dy = -reach; dy <= reach; ++dy) {
      for (int dx = -reach; dx <= reach; ++dx) {
        const int x = cx + dx, y = cy + dy;
        if (x < 0 || y < 0 || x >= static_cast<int>(width) || y >= static_cast<int>(height)) {continue;}
        const int cell = y * width + x;
        const auto p = position(cell);
        if (grid.free(cell) && std::hypot(p.first - px, p.second - py) <= coverage_width_ * 0.5) {
          covered_[cell] = 1;
        }
      }
    }
  }
  previous_x_ = sx;previous_y_ = sy;has_previous_position_ = true;

  if (!route_.empty()) {
    // A small connector may initially turn away before joining the scan strip.
    // Search across that bend, but bound advancement by route arc length so a
    // nearby parallel strip cannot cause an arbitrarily large progress jump.
    double best = std::numeric_limits<double>::infinity();
    double arc = 0.0;
    const double advance_limit = std::max(coverage_width_, 2.0 * std::min(travel, 0.5));
    const size_t end = std::min(route_.size(), cursor_ + static_cast<size_t>(max_index_advance_) + 1);
    size_t nearest = cursor_;
    for (size_t i = cursor_; i < end; ++i) {
      if (i > cursor_) {
        const auto previous = position(route_[i - 1]);
        const auto current = position(route_[i]);
        arc += std::hypot(current.first - previous.first, current.second - previous.second);
        if (arc > advance_limit) {break;}
      }
      const auto p = position(route_[i]);const double d = std::hypot(p.first - sx, p.second - sy);
      if (d < best) {best = d;nearest = i;}
    }
    cursor_ = nearest;
    for (size_t i = cursor_; i < route_.size(); ++i) {
      if ((i % 256) == 0) {check();}
      if (!grid.free(route_[i]) || (i > cursor_ && !grid.adjacent(route_[i - 1], route_[i]))) {
        const std::vector<int> remaining(route_.begin() + cursor_, route_.end());
        route_ = grid.repairRoute(planning_start, remaining, check);
        cursor_ = 0;
        if (!route_.empty()) {
          RCLCPP_INFO(node_->get_logger(), "Repaired remaining route around updated obstacles: %zu cells", route_.size());
        }
        break;
      }
    }
  }
  if (route_.empty()) {
    route_ = grid.coverageRoute(planning_start, line_spacing_, horizontal_snake_, covered_, check,
      boundary_pass_);
    cursor_ = 0;
    RCLCPP_INFO(node_->get_logger(), "Generated collision-checked coverage route: %zu cells", route_.size());
  }
  if (route_.empty()) {throw nav2_core::NoValidPathCouldBeFound("No reachable coverage route");}
  // Bypass a short dogleg inside the nominal swept area. Each shortcut is
  // collision checked; the radius is strictly less than scan-line spacing.
  double arc = 0.0;
  const double near_radius = std::min(coverage_width_ * 0.5, line_spacing_ * 0.49);
  size_t forward = cursor_;
  for (size_t i = cursor_; i < route_.size(); ++i) {
    if (i > cursor_) {
      const auto previous = position(route_[i - 1]);
      const auto current = position(route_[i]);
      arc += std::hypot(current.first - previous.first, current.second - previous.second);
      if (arc > coverage_width_) {break;}
    }
    const auto p = position(route_[i]);
    if (std::hypot(p.first - sx, p.second - sy) <= near_radius &&
      !grid.linePath(planning_start, route_[i]).empty())
    {
      forward = i;
    }
  }
  cursor_ = forward;
  auto connector = grid.linePath(planning_start, route_[cursor_]);
  if (connector.empty()) {connector = grid.shortestPath(planning_start, route_[cursor_], check);}
  if (connector.empty()) {
    route_.clear();cursor_ = 0;
    throw nav2_core::NoValidPathCouldBeFound("Coverage route is no longer reachable; retry after map update");
  }
  std::vector<int> cells = escape;
  cells.insert(cells.end(), connector.begin() + 1, connector.end());
  cells.insert(cells.end(), route_.begin() + cursor_ + 1, route_.end());
  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;path.header.stamp = node_->now();
  path.poses.push_back(start);
  for (size_t i = 0; i < cells.size(); ++i) {
    if ((i % 256) == 0) {check();}
    const auto p = position(cells[i]);
    const auto q = position(i + 1 < cells.size() ? cells[i + 1] : cells[i]);
    double yaw = i + 1 < cells.size() ? std::atan2(q.second - p.second, q.first - p.first) :
      (path.poses.size() > 1 ? 2.0 * std::atan2(path.poses.back().pose.orientation.z,
      path.poses.back().pose.orientation.w) : 0.0);
    path.poses.push_back(makePose(p.first, p.second, yaw));
  }
  return path;
}
}  // namespace snake_planner
PLUGINLIB_EXPORT_CLASS(snake_planner::SnakePlanner, nav2_core::GlobalPlanner)
