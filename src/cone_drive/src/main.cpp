#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "cone_drive/cone_driver.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<cone_drive::ConeDriver>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
