#include "cone_drive/cone_driver.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace cone_drive
{

using namespace std::chrono_literals;

ConeDriver::ConeDriver(const rclcpp::NodeOptions & options)
: Node("cone_driver", options),
  last_scan_time_(this->now())
{
  scan_timeout_sec_ = this->declare_parameter<double>("scan_timeout_sec", 0.5);
  max_detect_range_ = this->declare_parameter<double>("max_detect_range", 0.50);
  const double forward_fov_half_deg =
    this->declare_parameter<double>("forward_fov_half_deg", 90.0);
  forward_fov_half_rad_ = forward_fov_half_deg * M_PI / 180.0;
  linear_speed_ = this->declare_parameter<double>("linear_speed", 0.12);
  angular_kp_ = this->declare_parameter<double>("angular_kp", 1.5);
  max_angular_speed_ = this->declare_parameter<double>("max_angular_speed", 1.2);
  finish_confirm_scans_ = this->declare_parameter<int>("finish_confirm_scans", 3);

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
    "ConeDriver initialized (timeout: %.2f s, range: %.2f m, half_fov: %.1f deg)",
    scan_timeout_sec_,
    max_detect_range_,
    forward_fov_half_deg);
}

double ConeDriver::normalizeAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

std::vector<ScanPoint> ConeDriver::extractForwardPoints(
  const sensor_msgs::msg::LaserScan & scan) const
{
  std::vector<ScanPoint> points;
  points.reserve(scan.ranges.size());

  const double min_valid_range = std::max(static_cast<double>(scan.range_min), 0.01);
  const double max_valid_range = std::min(static_cast<double>(scan.range_max), max_detect_range_);

  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const float raw_range = scan.ranges[i];
    if (!std::isfinite(raw_range)) {
      continue;
    }

    const double range = static_cast<double>(raw_range);
    if (range < min_valid_range || range > max_valid_range) {
      continue;
    }

    const double raw_angle =
      static_cast<double>(scan.angle_min) +
      static_cast<double>(i) * static_cast<double>(scan.angle_increment);
    const double angle = normalizeAngle(raw_angle);

    if (std::abs(angle) <= forward_fov_half_rad_) {
      points.push_back(ScanPoint{angle, range});
    }
  }

  std::sort(
    points.begin(),
    points.end(),
    [](const ScanPoint & a, const ScanPoint & b) {
      return a.angle < b.angle;
    });

  return points;
}

bool ConeDriver::findLargestGapCenter(
  const std::vector<ScanPoint> & points,
  double & target_angle) const
{
  if (points.empty()) {
    return false;
  }

  if (points.size() == 1) {
    // Only a single point detected within range: steer toward the wider open side.
    const double left_gap = forward_fov_half_rad_ - points.front().angle;
    const double right_gap = points.front().angle - (-forward_fov_half_rad_);
    if (left_gap >= right_gap) {
      target_angle = 0.5 * (points.front().angle + forward_fov_half_rad_);
    } else {
      target_angle = 0.5 * (-forward_fov_half_rad_ + points.front().angle);
    }
    return true;
  }

  double max_gap = -1.0;
  std::size_t best_idx = 0;

  for (std::size_t i = 0; i + 1 < points.size(); ++i) {
    const double gap = points[i + 1].angle - points[i].angle;
    if (gap > max_gap) {
      max_gap = gap;
      best_idx = i;
    }
  }

  target_angle = 0.5 * (points[best_idx].angle + points[best_idx + 1].angle);
  return true;
}

void ConeDriver::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  last_scan_time_ = this->now();
  scan_received_ = true;

  if (timed_out_) {
    RCLCPP_INFO(this->get_logger(), "/scan recovered.");
    timed_out_ = false;
  }

  if (finished_) {
    publishStop();
    return;
  }

  const std::vector<ScanPoint> forward_points = extractForwardPoints(*msg);

  if (forward_points.empty()) {
    if (has_seen_cones_) {
      ++no_cone_count_;
      if (no_cone_count_ >= finish_confirm_scans_) {
        finished_ = true;
        RCLCPP_INFO(
          this->get_logger(),
          "Cones disappeared for %d consecutive scans. Finish line passed; stopping robot.",
          no_cone_count_);
      }
    } else {
      RCLCPP_INFO_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        2000,
        "Waiting for cones within %.2f m in front...",
        max_detect_range_);
    }
    publishStop();
    return;
  }

  has_seen_cones_ = true;
  no_cone_count_ = 0;

  double target_angle = 0.0;
  if (!findLargestGapCenter(forward_points, target_angle)) {
    publishStop();
    return;
  }

  const double angular_z = std::clamp(
    angular_kp_ * target_angle,
    -max_angular_speed_,
    max_angular_speed_);
  const double linear_x = linear_speed_ * std::max(0.4, std::cos(target_angle));

  publishCmdVel(linear_x, angular_z);
}

void ConeDriver::watchdogCallback()
{
  const double elapsed = (this->now() - last_scan_time_).seconds();
  if (elapsed > scan_timeout_sec_) {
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
