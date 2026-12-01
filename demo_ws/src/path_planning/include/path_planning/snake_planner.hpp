#ifndef SNAKE_PLANNER__SNAKE_PLANNER_HPP_
#define SNAKE_PLANNER__SNAKE_PLANNER_HPP_

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "tf2_ros/buffer.h"

namespace snake_planner
{

class SnakePlanner : public nav2_core::GlobalPlanner
{
public:
  SnakePlanner() = default;
  ~SnakePlanner() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker = nullptr) override;

private:
  nav_msgs::msg::Path generateSnakePath(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal);
  geometry_msgs::msg::PoseStamped makePose(double x, double y, double yaw);

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_;
  std::string global_frame_;

  double line_spacing_;
  double interpolation_resolution_;
  double safety_margin_;
  bool horizontal_snake_;
  double start_tolerance_;
  int max_index_advance_;
  double skip_radius_;

  bool in_coverage_mode_ = false;
  bool has_last_goal_ = false;
  double last_goal_x_ = 0.0;
  double last_goal_y_ = 0.0;
  size_t last_nearest_idx_ = 0;
};

}  // namespace snake_planner

#endif  // SNAKE_PLANNER__SNAKE_PLANNER_HPP_