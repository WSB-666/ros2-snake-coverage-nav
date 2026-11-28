#include "twist_converter/velocity_safety_node.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<twist_converter::VelocitySafetyNode>());
  rclcpp::shutdown();
  return 0;
}
