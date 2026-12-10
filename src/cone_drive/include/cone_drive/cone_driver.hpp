#ifndef CONE_DRIVE__CONE_DRIVER_HPP_
#define CONE_DRIVE__CONE_DRIVER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

namespace cone_drive
{

class ConeDriver : public rclcpp::Node
{
public:
  explicit ConeDriver(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void watchdogCallback();

  void publishCmdVel(double linear_x, double angular_z);
  void publishStop();

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  rclcpp::Time last_scan_time_;
  bool scan_received_{false};
  bool timed_out_{false};
  double scan_timeout_sec_{0.5};
};

}  // namespace cone_drive

#endif  // CONE_DRIVE__CONE_DRIVER_HPP_
