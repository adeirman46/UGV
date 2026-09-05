#include <memory>
#include <rclcpp/rclcpp.hpp>
#include "ugv_lidar/lidar_health_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ugv_lidar::LidarHealthNode>(rclcpp::NodeOptions()));
  rclcpp::shutdown();
  return 0;
}
