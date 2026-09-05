#include <memory>
#include <rclcpp/rclcpp.hpp>
#include "ugv_camera/camera_health_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ugv_camera::CameraHealthNode>(rclcpp::NodeOptions()));
  rclcpp::shutdown();
  return 0;
}
