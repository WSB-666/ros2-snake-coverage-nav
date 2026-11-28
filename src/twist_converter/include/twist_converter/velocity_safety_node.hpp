#ifndef TWIST_CONVERTER__VELOCITY_SAFETY_NODE_HPP_
#define TWIST_CONVERTER__VELOCITY_SAFETY_NODE_HPP_

#include <chrono>
#include <deque>
#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include "twist_converter/braking_guard.hpp"

namespace twist_converter
{
// Final velocity stage: validate sensors, check swept braking space, publish a stamped command.
class VelocitySafetyNode : public rclcpp::Node
{
public:
  VelocitySafetyNode();

private:
  using Steady = std::chrono::steady_clock;
  static tf2::Transform transform(const geometry_msgs::msg::Transform & t);
  bool fresh(const builtin_interfaces::msg::Time & stamp) const;
  bool validScan(const sensor_msgs::msg::LaserScan & scan) const;
  double scale();
  void publish();

  bool enabled_;
  double timeout_;
  std::string base_, fixed_;
  braking_guard::Config config_;
  geometry_msgs::msg::Twist command_;
  Steady::time_point command_time_{};
  Steady::time_point scan_time_{}, odom_time_{};
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  struct ScanRecord
  {
    sensor_msgs::msg::LaserScan::ConstSharedPtr message;
    Steady::time_point received;
  };
  std::deque<ScanRecord> scans_;
  nav_msgs::msg::Odometry::ConstSharedPtr odom_;
  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace twist_converter
#endif
