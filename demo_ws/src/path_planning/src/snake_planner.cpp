#include "path_planning/snake_planner.hpp"

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "pluginlib/class_list_macros.hpp"

namespace snake_planner
{

void SnakePlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent.lock();
  if (!node_) {
    throw std::runtime_error("Unable to lock parent node");
  }

  tf_ = tf;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros->getCostmap();
  global_frame_ = costmap_ros->getGlobalFrameID();

  const std::string prefix = name + ".";

  node_->declare_parameter(prefix + "line_spacing", 0.5);
  node_->declare_parameter(prefix + "interpolation_resolution", 0.2);
  node_->declare_parameter(prefix + "safety_margin", 0.4);
  node_->declare_parameter(prefix + "horizontal_snake", true);
  node_->declare_parameter(prefix + "start_tolerance", 0.5);
  node_->declare_parameter(prefix + "max_index_advance", 30);
  node_->declare_parameter(prefix + "skip_radius", 0.25);

  node_->get_parameter(prefix + "line_spacing", line_spacing_);
  node_->get_parameter(prefix + "interpolation_resolution", interpolation_resolution_);
  node_->get_parameter(prefix + "safety_margin", safety_margin_);
  node_->get_parameter(prefix + "horizontal_snake", horizontal_snake_);
  node_->get_parameter(prefix + "start_tolerance", start_tolerance_);
  node_->get_parameter(prefix + "max_index_advance", max_index_advance_);
  node_->get_parameter(prefix + "skip_radius", skip_radius_);

  RCLCPP_INFO(
    node_->get_logger(),
    "SnakePlanner configured: spacing=%.2f, res=%.2f, margin=%.2f, horiz=%d, start_tol=%.2f, max_idx_adv=%d, skip_r=%.2f",
    line_spacing_, interpolation_resolution_, safety_margin_, horizontal_snake_,
    start_tolerance_, max_index_advance_, skip_radius_);
}

void SnakePlanner::cleanup()
{
  in_coverage_mode_ = false;
  has_last_goal_ = false;
  last_nearest_idx_ = 0;
}

void SnakePlanner::activate() {}
void SnakePlanner::deactivate() {}

geometry_msgs::msg::PoseStamped SnakePlanner::makePose(double x, double y, double yaw)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.stamp = node_->now();
  pose.header.frame_id = global_frame_;
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.position.z = 0.0;
  pose.pose.orientation.x = 0.0;
  pose.pose.orientation.y = 0.0;
  pose.pose.orientation.z = std::sin(yaw / 2.0);
  pose.pose.orientation.w = std::cos(yaw / 2.0);
  return pose;
}

nav_msgs::msg::Path SnakePlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> /*cancel_checker*/)
{
  return generateSnakePath(start, goal);
}

nav_msgs::msg::Path SnakePlanner::generateSnakePath(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  nav_msgs::msg::Path path;
  path.header.stamp = node_->now();
  path.header.frame_id = global_frame_;

  double gx = goal.pose.position.x;
  double gy = goal.pose.position.y;

  bool new_goal = false;
  if (!has_last_goal_) {
    new_goal = true;
  } else {
    double dg = std::hypot(gx - last_goal_x_, gy - last_goal_y_);
    if (dg > 0.1) new_goal = true;
  }

  if (new_goal) {
    in_coverage_mode_ = false;
    last_nearest_idx_ = 0;
    last_goal_x_ = gx;
    last_goal_y_ = gy;
    has_last_goal_ = true;
    RCLCPP_INFO(node_->get_logger(),
      "New goal (%.2f, %.2f); resetting coverage state", gx, gy);
  }

  double origin_x = costmap_->getOriginX();
  double origin_y = costmap_->getOriginY();
  double size_x = costmap_->getSizeInMetersX();
  double size_y = costmap_->getSizeInMetersY();

  double x_min = origin_x + safety_margin_;
  double y_min = origin_y + safety_margin_;
  double x_max = origin_x + size_x - safety_margin_;
  double y_max = origin_y + size_y - safety_margin_;

  std::vector<geometry_msgs::msg::PoseStamped> snake_poses;

  auto appendArc = [&](double cx, double cy, double r,
                       double theta_start, double theta_end,
                       bool reverse_dir, int n_pts) {
    for (int k = 1; k < n_pts; ++k) {
      double t = static_cast<double>(k) / n_pts;
      double theta = theta_start + (theta_end - theta_start) * t;
      double x = cx + r * std::cos(theta);
      double yy = cy + r * std::sin(theta);

      double tdx = -std::sin(theta);
      double tdy = std::cos(theta);
      if (reverse_dir) {
        tdx = -tdx;
        tdy = -tdy;
      }
      double yaw_t = std::atan2(tdy, tdx);
      snake_poses.push_back(makePose(x, yy, yaw_t));
    }
  };

  if (horizontal_snake_) {
    int num_lines = static_cast<int>(std::floor((y_max - y_min) / line_spacing_)) + 1;

    for (int i = 0; i < num_lines; ++i) {
      double y = y_min + i * line_spacing_;
      if (y > y_max) y = y_max;
      bool ltr = (i % 2 == 0);

      bool is_last = (i == num_lines - 1);
      double next_y = is_last ? y : std::min(y + line_spacing_, y_max);
      double arc_r = (next_y - y) / 2.0;
      bool has_arc = (!is_last) && (arc_r > 0.05) && (arc_r < (x_max - x_min) * 0.4);

      double x_start = ltr ? x_min : x_max;
      double x_line_end = has_arc ? (ltr ? x_max - arc_r : x_min + arc_r)
                                  : (ltr ? x_max : x_min);
      double yaw = ltr ? 0.0 : M_PI;

      double dx = x_line_end - x_start;
      int num_pts = std::max(2, static_cast<int>(std::fabs(dx) / interpolation_resolution_) + 1);
      double step = dx / (num_pts - 1);
      for (int j = 0; j < num_pts; ++j) {
        double x = x_start + j * step;
        snake_poses.push_back(makePose(x, y, yaw));
      }

      if (has_arc) {
        double cx = ltr ? (x_max - arc_r) : (x_min + arc_r);
        double cy = y + arc_r;
        int n_arc = std::max(3, static_cast<int>(M_PI * arc_r / interpolation_resolution_));

        if (ltr) {
          appendArc(cx, cy, arc_r, -M_PI_2, M_PI_2, false, n_arc);
        } else {
          appendArc(cx, cy, arc_r, 3.0 * M_PI_2, M_PI_2, true, n_arc);
        }
      }
    }
  } else {
    int num_lines = static_cast<int>(std::floor((x_max - x_min) / line_spacing_)) + 1;
    for (int i = 0; i < num_lines; ++i) {
      double x = x_min + i * line_spacing_;
      if (x > x_max) x = x_max;
      bool bottom_to_top = (i % 2 == 0);

      bool is_last = (i == num_lines - 1);
      double next_x = is_last ? x : std::min(x + line_spacing_, x_max);
      double arc_r = (next_x - x) / 2.0;
      bool has_arc = (!is_last) && (arc_r > 0.05) && (arc_r < (y_max - y_min) * 0.4);

      double y_start = bottom_to_top ? y_min : y_max;
      double y_line_end = has_arc ? (bottom_to_top ? y_max - arc_r : y_min + arc_r)
                                   : (bottom_to_top ? y_max : y_min);
      double yaw = bottom_to_top ? M_PI_2 : -M_PI_2;

      double dy = y_line_end - y_start;
      int num_pts = std::max(2, static_cast<int>(std::fabs(dy) / interpolation_resolution_) + 1);
      double step = dy / (num_pts - 1);
      for (int j = 0; j < num_pts; ++j) {
        double yy = y_start + j * step;
        snake_poses.push_back(makePose(x, yy, yaw));
      }

      if (has_arc) {
        double cx = x + arc_r;
        double cy = bottom_to_top ? (y_max - arc_r) : (y_min + arc_r);
        int n_arc = std::max(3, static_cast<int>(M_PI * arc_r / interpolation_resolution_));

        if (bottom_to_top) {
          appendArc(cx, cy, arc_r, M_PI, 0.0, true, n_arc);
        } else {
          appendArc(cx, cy, arc_r, M_PI, 2.0 * M_PI, false, n_arc);
        }
      }
    }
  }

  if (snake_poses.empty()) {
    RCLCPP_WARN(node_->get_logger(), "No snake poses generated");
    return path;
  }

  double sx = start.pose.position.x;
  double sy = start.pose.position.y;

  double first_x = snake_poses.front().pose.position.x;
  double first_y = snake_poses.front().pose.position.y;
  double dist_to_start = std::hypot(first_x - sx, first_y - sy);

  if (!in_coverage_mode_ && dist_to_start < start_tolerance_) {
    in_coverage_mode_ = true;
    last_nearest_idx_ = 0;
    RCLCPP_INFO(node_->get_logger(),
      "Entering coverage mode: dist=%.2f < tol=%.2f", dist_to_start, start_tolerance_);
  }

  if (!in_coverage_mode_) {
    double dx0 = first_x - sx;
    double dy0 = first_y - sy;
    double dist0 = std::hypot(dx0, dy0);
    double yaw_line = std::atan2(dy0, dx0);

    double qz = snake_poses.front().pose.orientation.z;
    double qw = snake_poses.front().pose.orientation.w;
    double yaw_target = 2.0 * std::atan2(qz, qw);

    double yaw_diff = yaw_target - yaw_line;
    while (yaw_diff > M_PI) yaw_diff -= 2.0 * M_PI;
    while (yaw_diff < -M_PI) yaw_diff += 2.0 * M_PI;

    if (dist0 > interpolation_resolution_) {
      int n0 = std::max(2, static_cast<int>(dist0 / interpolation_resolution_) + 1);
      const double blend_ratio = 0.4;
      const double blend_start = 1.0 - blend_ratio;

      for (int i = 0; i < n0 - 1; ++i) {
        double t = static_cast<double>(i) / (n0 - 1);
        double yaw_t;
        if (t < blend_start) {
          yaw_t = yaw_line;
        } else {
          double alpha = (t - blend_start) / blend_ratio;
          alpha = alpha * alpha * (3.0 - 2.0 * alpha);
          yaw_t = yaw_line + alpha * yaw_diff;
        }
        path.poses.push_back(makePose(sx + dx0 * t, sy + dy0 * t, yaw_t));
      }
    }

    for (const auto & p : snake_poses) {
      path.poses.push_back(p);
    }

    RCLCPP_INFO(node_->get_logger(),
      "APPROACHING: dist_to_start=%.2f, total %zu poses", dist_to_start, path.poses.size());
  } else {

    size_t search_start = last_nearest_idx_;
    size_t search_end = std::min(
      snake_poses.size(),
      last_nearest_idx_ + static_cast<size_t>(max_index_advance_));

    size_t nearest_idx = search_start;
    double best_dist = std::numeric_limits<double>::max();
    for (size_t i = search_start; i < search_end; ++i) {
      double dx = snake_poses[i].pose.position.x - sx;
      double dy = snake_poses[i].pose.position.y - sy;
      double d = std::hypot(dx, dy);
      if (d < best_dist) {
        best_dist = d;
        nearest_idx = i;
      }
    }

    last_nearest_idx_ = nearest_idx;

    size_t output_start = nearest_idx;
    while (output_start + 1 < snake_poses.size()) {
      double dx = snake_poses[output_start].pose.position.x - sx;
      double dy = snake_poses[output_start].pose.position.y - sy;
      if (std::hypot(dx, dy) < skip_radius_) {
        output_start++;
      } else {
        break;
      }
    }

    for (size_t i = output_start; i < snake_poses.size(); ++i) {
      path.poses.push_back(snake_poses[i]);
    }

    RCLCPP_INFO(
      node_->get_logger(),
      "COVERING: nearest_idx=%zu, output_start=%zu, best_dist=%.2f, out %zu",
      nearest_idx, output_start, best_dist, path.poses.size());

    if (nearest_idx + 5 >= snake_poses.size()) {
      in_coverage_mode_ = false;
      last_nearest_idx_ = 0;
      RCLCPP_INFO(node_->get_logger(), "Coverage complete; resetting");
    }
  }

  return path;
}

}  // namespace snake_planner

PLUGINLIB_EXPORT_CLASS(snake_planner::SnakePlanner, nav2_core::GlobalPlanner)