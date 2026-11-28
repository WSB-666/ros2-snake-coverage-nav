#include "twist_converter/velocity_safety_node.hpp"

#include <cmath>
#include <stdexcept>

namespace twist_converter
{
VelocitySafetyNode::VelocitySafetyNode() : Node("twist_to_twist_stamped")
{
  enabled_ = declare_parameter("safety_enabled", true);
  config_.radius = declare_parameter("robot_radius", 0.27);
  config_.margin = declare_parameter("safety_margin", 0.08);
  config_.reaction_time = declare_parameter("reaction_time", 0.30);
  config_.deceleration = declare_parameter("braking_deceleration", 0.40);
  timeout_ = declare_parameter("data_timeout", 0.20);
  base_ = declare_parameter("base_frame", std::string("base_footprint"));
  fixed_ = declare_parameter("odom_frame", std::string("odom"));
  if (!(config_.radius > 0 && config_.margin >= 0 && config_.reaction_time > 0 &&
    config_.deceleration > 0 && timeout_ > 0 &&
    config_.reaction_time >= timeout_ + 0.05) ||
    !std::isfinite(config_.radius + config_.margin + config_.reaction_time +
    config_.deceleration + timeout_))
  {throw std::invalid_argument("Invalid braking guard parameters");}
  buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
  publisher_ = create_publisher<geometry_msgs::msg::TwistStamped>(
    "/diff_drive_controller/cmd_vel", 10);
  subscription_ = create_subscription<geometry_msgs::msg::Twist>("/cmd_vel", 10,
    [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
      command_ = *msg;
      command_time_ = Steady::now();
    });
  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
      scan_ = msg;
      scan_time_ = Steady::now();
      scans_.push_back({msg, scan_time_});
      while (scans_.size() > 3) {scans_.pop_front();}
    });
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/diff_drive_controller/odom", rclcpp::SensorDataQoS(),
    [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
      odom_ = msg;
      odom_time_ = Steady::now();
    });
  timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {publish();});
  RCLCPP_INFO(get_logger(), "Speed-dependent braking guard %s: radius %.2fm, margin %.2fm, "
    "delay %.2fs, deceleration %.2fm/s^2", enabled_ ? "enabled" : "disabled",
    config_.radius, config_.margin, config_.reaction_time, config_.deceleration);
}

tf2::Transform VelocitySafetyNode::transform(const geometry_msgs::msg::Transform & t)
{
  return tf2::Transform(tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
    tf2::Vector3(t.translation.x, t.translation.y, t.translation.z));
}

bool VelocitySafetyNode::fresh(const builtin_interfaces::msg::Time & stamp) const
{
  const double age = (now() - rclcpp::Time(stamp)).seconds();
  return age >= -0.1 && age <= timeout_;
}

bool VelocitySafetyNode::validScan(const sensor_msgs::msg::LaserScan & scan) const
{
  const double span = std::abs(scan.angle_increment) * scan.ranges.size();
  if (!std::isfinite(span) || span < 6.0 || !std::isfinite(scan.angle_min) ||
    !std::isfinite(scan.range_min) || !std::isfinite(scan.range_max) ||
    scan.range_min < 0.0 || scan.range_max < 2.0)
  {return false;}
  for (const auto range : scan.ranges) {
    // +inf is a valid no-return reading. NaN, -inf and below-min are unknown.
    if (std::isinf(range) && range > 0) {continue;}
    if (!std::isfinite(range) || range < scan.range_min) {return false;}
  }
  return true;
}

double VelocitySafetyNode::scale()
{
  if (!scan_ || !odom_ || !fresh(scan_->header.stamp) || !fresh(odom_->header.stamp) ||
    std::chrono::duration<double>(Steady::now() - scan_time_).count() > timeout_ ||
    std::chrono::duration<double>(Steady::now() - odom_time_).count() > timeout_ ||
    !std::isfinite(odom_->twist.twist.linear.x) ||
    !std::isfinite(odom_->twist.twist.angular.z))
  {
    return 0.0;
  }
  // A newly invalid scan is not hidden by an older valid one.
  if (!validScan(*scan_)) {return 0.0;}
  try {
    const auto base_tf = buffer_->lookupTransform(base_, fixed_, tf2::TimePointZero);
    if (!fresh(base_tf.header.stamp)) {return 0.0;}
    // TF may trail the newest laser timestamp by a few milliseconds. Choose the
    // newest transformable scan, retaining the same strict age/receipt watchdogs.
    // Every candidate is motion-compensated into the latest base pose.
    for (auto it = scans_.rbegin(); it != scans_.rend(); ++it) {
      const auto & scan = *it->message;
      if (scan.header.frame_id != scan_->header.frame_id || !fresh(scan.header.stamp) ||
        std::chrono::duration<double>(Steady::now() - it->received).count() > timeout_ ||
        !validScan(scan))
      {continue;}
      if (!buffer_->canTransform(fixed_, scan.header.frame_id, rclcpp::Time(scan.header.stamp))) {
        continue;
      }
      const auto scan_tf = buffer_->lookupTransform(fixed_, scan.header.frame_id,
        rclcpp::Time(scan.header.stamp));
      const auto to_base = transform(base_tf.transform) * transform(scan_tf.transform);
      std::vector<braking_guard::Point> points;
      points.reserve(scan.ranges.size());
      for (size_t i = 0; i < scan.ranges.size(); ++i) {
        const double range = scan.ranges[i];
        if (!std::isfinite(range) || range > scan.range_max) {continue;}
        const double angle = scan.angle_min + i * scan.angle_increment;
        const auto p = to_base * tf2::Vector3(range * std::cos(angle), range * std::sin(angle), 0);
        points.push_back({p.x(), p.y()});
      }
      return braking_guard::commandScale(points, command_.linear.x, command_.angular.z,
        odom_->twist.twist.linear.x, odom_->twist.twist.angular.z, config_);
    }
    return 0.0;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "Braking guard waiting for fresh scan transforms: %s", ex.what());
    return 0.0;
  }
}

void VelocitySafetyNode::publish()
{
  geometry_msgs::msg::TwistStamped out;
  out.header.stamp = now();
  out.header.frame_id = base_;
  if (std::chrono::duration<double>(Steady::now() - command_time_).count() <= timeout_ &&
    std::isfinite(command_.linear.x) && std::isfinite(command_.angular.z))
  {
    const double factor = enabled_ ? scale() : 1.0;
    // Scale both components to preserve the planned turning radius. Zero other axes.
    out.twist.linear.x = command_.linear.x * factor;
    out.twist.angular.z = command_.angular.z * factor;
  }
  publisher_->publish(out);
}

}  // namespace twist_converter
