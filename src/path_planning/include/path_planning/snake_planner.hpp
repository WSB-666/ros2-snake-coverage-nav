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
  geometry_msgs::msg::PoseStamped makePose(double x, double y, double yaw);

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_;
  std::string global_frame_;

  double line_spacing_ = 0.5;
  double safety_margin_ = 0.08;
  double coverage_width_ = 0.5;
  bool horizontal_snake_ = false;
  bool global_serpentine_ = true;
  bool align_with_entry_ = false;
  bool boundary_pass_ = false;
  int max_index_advance_ = 30;

  bool has_last_goal_ = false;
  double last_goal_x_ = 0.0, last_goal_y_ = 0.0;
  size_t cursor_ = 0;
  std::vector<int> route_;
  std::vector<uint8_t> covered_;
  std::vector<int> deferred_;
  unsigned int width_ = 0, height_ = 0;
  double resolution_ = 0.0, origin_x_ = 0.0, origin_y_ = 0.0;
  double previous_x_ = 0.0, previous_y_ = 0.0;
  bool has_previous_position_ = false;

};

}  // namespace snake_planner

#endif  // SNAKE_PLANNER__SNAKE_PLANNER_HPP_
