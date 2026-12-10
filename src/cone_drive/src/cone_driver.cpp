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
  safety_radius_ = this->declare_parameter<double>("safety_radius", 0.155);
  min_gap_width_ = this->declare_parameter<double>("min_gap_width", 0.20);
  const double min_gap_angle_deg =
    this->declare_parameter<double>("min_gap_angle_deg", 20.0);
  min_gap_angle_rad_ = min_gap_angle_deg * M_PI / 180.0;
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
    "ConeDriver initialized (timeout: %.2f s, range: %.2f m, half_fov: %.1f deg, safety_radius: %.3f m)",
    scan_timeout_sec_,
    max_detect_range_,
    forward_fov_half_deg,
    safety_radius_);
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

std::vector<ScanPoint> ConeDriver::addVirtualBoundaryPoints(
  const std::vector<ScanPoint> & points) const
{
  std::vector<ScanPoint> augmented;
  augmented.reserve(points.size() + 2);
  augmented.push_back(ScanPoint{-forward_fov_half_rad_, max_detect_range_});
  augmented.insert(augmented.end(), points.begin(), points.end());
  augmented.push_back(ScanPoint{forward_fov_half_rad_, max_detect_range_});
  return augmented;
}

bool ConeDriver::findLargestGapCenter(
  const std::vector<ScanPoint> & points,
  double & target_angle) const
{
  if (points.empty()) {
    return false;
  }

  const std::vector<ScanPoint> augmented = addVirtualBoundaryPoints(points);

  double max_gap = -1.0;
  std::size_t best_idx = 0;
  bool found = false;

  for (std::size_t i = 0; i + 1 < augmented.size(); ++i) {
    const ScanPoint & p1 = augmented[i];
    const ScanPoint & p2 = augmented[i + 1];
    const double gap_angle = p2.angle - p1.angle;
    if (gap_angle < min_gap_angle_rad_) {
      continue;
    }

    const double x1 = p1.range * std::cos(p1.angle);
    const double y1 = p1.range * std::sin(p1.angle);
    const double x2 = p2.range * std::cos(p2.angle);
    const double y2 = p2.range * std::sin(p2.angle);
    const double chord_width = std::hypot(x2 - x1, y2 - y1);
    if (chord_width < min_gap_width_) {
      continue;
    }

    if (gap_angle > max_gap) {
      max_gap = gap_angle;
      best_idx = i;
      found = true;
    }
  }

  if (!found) {
    return false;
  }

  target_angle = 0.5 * (augmented[best_idx].angle + augmented[best_idx + 1].angle);
  return true;
}

double ConeDriver::applySafetyBubbleAvoidance(
  const std::vector<ScanPoint> & points,
  double target_angle) const
{
  double push_left = 0.0;
  double push_right = 0.0;

  for (const auto & pt : points) {
    if (pt.range <= 0.0) {
      continue;
    }

    const double bubble_half_angle =
      (pt.range <= safety_radius_) ? M_PI_2 : std::asin(safety_radius_ / pt.range);

    const double diff = target_angle - pt.angle;
    if (std::abs(diff) < bubble_half_angle) {
      if (diff >= 0.0) {
        // Obstacle is on the right (inner-corner) side of target_angle -> push left.
        push_left = std::max(push_left, bubble_half_angle - diff);
      } else {
        // Obstacle is on the left (inner-corner) side of target_angle -> push right.
        push_right = std::max(push_right, bubble_half_angle + diff);
      }
    }
  }

  const double corrected = target_angle + push_left - push_right;
  return std::clamp(corrected, -forward_fov_half_rad_, forward_fov_half_rad_);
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

  const double safe_target_angle = applySafetyBubbleAvoidance(forward_points, target_angle);

  const double angular_z = std::clamp(
    angular_kp_ * safe_target_angle,
    -max_angular_speed_,
    max_angular_speed_);
  const double linear_x = linear_speed_ * std::max(0.4, std::cos(safe_target_angle));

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
