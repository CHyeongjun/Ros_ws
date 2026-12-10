#include "cone_drive/cone_driver.hpp"

#include <chrono>

namespace cone_drive
{

using namespace std::chrono_literals;

ConeDriver::ConeDriver(const rclcpp::NodeOptions & options)
: Node("cone_driver", options),
  last_scan_time_(this->now())
{
  scan_timeout_sec_ = this->declare_parameter<double>("scan_timeout_sec", 0.5);

  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan",
    rclcpp::SensorDataQoS(),
    std::bind(&ConeDriver::scanCallback, this, std::placeholders::_1));

  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);

  watchdog_timer_ = this->create_wall_timer(
    100ms,
    std::bind(&ConeDriver::watchdogCallback, this));

  RCLCPP_INFO(
    this->get_logger(),
    "ConeDriver initialized (scan timeout: %.2f s)",
    scan_timeout_sec_);
}

void ConeDriver::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  (void)msg;
  last_scan_time_ = this->now();
  scan_received_ = true;

  if (timed_out_) {
    RCLCPP_INFO(this->get_logger(), "/scan recovered.");
    timed_out_ = false;
  }

  // Base skeleton: keep robot stopped until gap-follower logic is implemented.
  publishStop();
}

void ConeDriver::watchdogCallback()
{
  const double elapsed = (this->now() - last_scan_time_).seconds();
  if (!scan_received_ || elapsed > scan_timeout_sec_) {
    if (!timed_out_) {
      RCLCPP_WARN(
        this->get_logger(),
        "/scan timeout (%.2f s > %.2f s). Stopping robot.",
        elapsed,
        scan_timeout_sec_);
      timed_out_ = true;
    }
    publishStop();
  }
}

void ConeDriver::publishCmdVel(double linear_x, double angular_z)
{
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = this->now();
  cmd.header.frame_id = "base_link";
  cmd.twist.linear.x = linear_x;
  cmd.twist.angular.z = angular_z;
  cmd_vel_pub_->publish(cmd);
}

void ConeDriver::publishStop()
{
  publishCmdVel(0.0, 0.0);
}

}  // namespace cone_drive
