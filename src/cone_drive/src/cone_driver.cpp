#include "cone_drive/cone_driver.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace cone_drive
{

using namespace std::chrono_literals;

ConeDriver::ConeDriver(const rclcpp::NodeOptions & options)
: Node("cone_driver", options),
  last_scan_time_(this->now()),
  finish_cross_start_time_(this->now())
{
  scan_timeout_sec_ = this->declare_parameter<double>("scan_timeout_sec", scan_timeout_sec_);
  max_detect_range_ = this->declare_parameter<double>("max_detect_range", max_detect_range_);
  finish_detect_range_ =
    this->declare_parameter<double>("finish_detect_range", finish_detect_range_);
  const double forward_fov_half_deg =
    this->declare_parameter<double>("forward_fov_half_deg", 75.0);
  forward_fov_half_rad_ = forward_fov_half_deg * M_PI / 180.0;
  safety_radius_ = this->declare_parameter<double>("safety_radius", safety_radius_);
  cluster_distance_threshold_ =
    this->declare_parameter<double>("cluster_distance_threshold", cluster_distance_threshold_);
  max_cone_diameter_ =
    this->declare_parameter<double>("max_cone_diameter", max_cone_diameter_);
  min_gap_width_ = this->declare_parameter<double>("min_gap_width", min_gap_width_);
  const double min_gap_angle_deg =
    this->declare_parameter<double>("min_gap_angle_deg", 20.0);
  min_gap_angle_rad_ = min_gap_angle_deg * M_PI / 180.0;
  front_block_distance_ =
    this->declare_parameter<double>("front_block_distance", front_block_distance_);
  const double front_block_half_angle_deg =
    this->declare_parameter<double>("front_block_half_angle_deg", 30.0);
  front_block_half_angle_rad_ = front_block_half_angle_deg * M_PI / 180.0;
  pivot_turn_speed_ = this->declare_parameter<double>("pivot_turn_speed", pivot_turn_speed_);
  linear_speed_ = this->declare_parameter<double>("linear_speed", linear_speed_);
  angular_kp_ = this->declare_parameter<double>("angular_kp", angular_kp_);
  max_angular_speed_ = this->declare_parameter<double>("max_angular_speed", max_angular_speed_);
  finish_confirm_scans_ =
    this->declare_parameter<int>("finish_confirm_scans", finish_confirm_scans_);
  finish_cross_duration_sec_ =
    this->declare_parameter<double>("finish_cross_duration_sec", finish_cross_duration_sec_);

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
    "ConeDriver initialized (timeout: %.2f s, range: %.2f m, half_fov: %.1f deg, "
    "safety_radius: %.3f m, front_block: %.2f m)",
    scan_timeout_sec_,
    max_detect_range_,
    forward_fov_half_deg,
    safety_radius_,
    front_block_distance_);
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

std::vector<ConeCluster> ConeDriver::extractConeClusters(
  const std::vector<ScanPoint> & points) const
{
  std::vector<ConeCluster> clusters;
  if (points.empty()) {
    return clusters;
  }

  auto toXY = [](const ScanPoint & pt) {
      return std::pair<double, double>{
        pt.range * std::cos(pt.angle),
        pt.range * std::sin(pt.angle)};
    };

  auto [prev_x, prev_y] = toXY(points.front());
  double first_x = prev_x;
  double first_y = prev_y;
  double sum_x = prev_x;
  double sum_y = prev_y;
  std::size_t count = 1;

  auto flushCluster = [&]() {
      const double cx = sum_x / static_cast<double>(count);
      const double cy = sum_y / static_cast<double>(count);
      const double width = std::hypot(prev_x - first_x, prev_y - first_y);
      clusters.push_back(
        ConeCluster{
          cx,
          cy,
          std::atan2(cy, cx),
          std::hypot(cx, cy),
          width,
          count});
    };

  for (std::size_t i = 1; i < points.size(); ++i) {
    const auto [x, y] = toXY(points[i]);
    if (std::hypot(x - prev_x, y - prev_y) <= cluster_distance_threshold_) {
      sum_x += x;
      sum_y += y;
      ++count;
    } else {
      flushCluster();
      first_x = x;
      first_y = y;
      sum_x = x;
      sum_y = y;
      count = 1;
    }
    prev_x = x;
    prev_y = y;
  }
  flushCluster();

  return clusters;
}

bool ConeDriver::findConePairMidpoint(
  const std::vector<ConeCluster> & clusters,
  const std::vector<ScanPoint> & points,
  double & target_angle) const
{
  const ConeCluster * nearest_left = nullptr;
  const ConeCluster * nearest_right = nullptr;

  for (const auto & c : clusters) {
    if (c.x <= 0.02 || c.width > max_cone_diameter_) {
      continue;
    }
    if (c.y > 0.0) {
      if (nearest_left == nullptr || c.range < nearest_left->range) {
        nearest_left = &c;
      }
    } else if (c.y < 0.0) {
      if (nearest_right == nullptr || c.range < nearest_right->range) {
        nearest_right = &c;
      }
    }
  }

  if (nearest_left == nullptr || nearest_right == nullptr) {
    return false;
  }

  const double pair_width = std::hypot(
    nearest_left->x - nearest_right->x,
    nearest_left->y - nearest_right->y);
  if (pair_width < min_gap_width_) {
    return false;
  }

  const double mid_x = 0.5 * (nearest_left->x + nearest_right->x);
  const double mid_y = 0.5 * (nearest_left->y + nearest_right->y);
  const double mid_angle = std::atan2(mid_y, mid_x);
  const double mid_range = std::hypot(mid_x, mid_y);

  // Reject the pair if any raw scan point directly blocks the midpoint corridor.
  for (const auto & pt : points) {
    if (std::abs(pt.angle - mid_angle) < 0.14 && pt.range < mid_range + 0.05) {
      return false;
    }
  }

  target_angle = mid_angle;
  return true;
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

  auto searchPassableGap = [this](
    const std::vector<ScanPoint> & pts,
    double & out_angle) -> bool
  {
    double best_score = -1.0;
    std::size_t best_idx = 0;
    bool found = false;

    for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
      const ScanPoint & p1 = pts[i];
      const ScanPoint & p2 = pts[i + 1];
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

      // Weight gaps by cos(mid_angle) to favor the forward corridor over
      // side gaps between consecutive cones on the same wall.
      const double mid_angle = 0.5 * (p1.angle + p2.angle);
      const double forward_weight = std::max(0.1, std::cos(mid_angle));
      const double score = gap_angle * forward_weight;

      if (score > best_score) {
        best_score = score;
        best_idx = i;
        found = true;
      }
    }

    if (!found) {
      return false;
    }

    out_angle = 0.5 * (pts[best_idx].angle + pts[best_idx + 1].angle);
    return true;
  };

  // Priority 1: Prefer the largest passable gap between actual detected cones
  // so wide-spaced cones are not overridden by outer virtual boundary gaps.
  if (searchPassableGap(points, target_angle)) {
    return true;
  }

  // Priority 2: Fallback to FOV virtual boundaries (e.g., 90-deg sharp corner
  // where only one side/wall of cones is visible).
  const std::vector<ScanPoint> augmented = addVirtualBoundaryPoints(points);
  return searchPassableGap(augmented, target_angle);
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

bool ConeDriver::isFrontBlocked(const std::vector<ScanPoint> & points) const
{
  for (const auto & pt : points) {
    if (std::abs(pt.angle) <= front_block_half_angle_rad_ && pt.range <= front_block_distance_) {
      return true;
    }
  }
  return false;
}

double ConeDriver::chooseWiderSideTurnDirection(
  const sensor_msgs::msg::LaserScan & scan) const
{
  double left_sum = 0.0;
  double right_sum = 0.0;
  int left_count = 0;
  int right_count = 0;

  const double min_valid_range = std::max(static_cast<double>(scan.range_min), 0.01);
  const double max_range = static_cast<double>(scan.range_max);

  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double raw_angle =
      static_cast<double>(scan.angle_min) +
      static_cast<double>(i) * static_cast<double>(scan.angle_increment);
    const double angle = normalizeAngle(raw_angle);

    if (std::abs(angle) > forward_fov_half_rad_ || std::abs(angle) < 1e-4) {
      continue;
    }

    const float raw_range = scan.ranges[i];
    double eff_range = 0.0;
    if (std::isinf(raw_range) && raw_range > 0.0f) {
      eff_range = max_range;
    } else if (std::isfinite(raw_range) && static_cast<double>(raw_range) >= min_valid_range) {
      eff_range = std::min(static_cast<double>(raw_range), max_range);
    } else {
      continue;
    }

    if (angle > 0.0) {
      left_sum += eff_range;
      ++left_count;
    } else {
      right_sum += eff_range;
      ++right_count;
    }
  }

  const double left_avg = (left_count > 0) ? (left_sum / left_count) : 0.0;
  const double right_avg = (right_count > 0) ? (right_sum / right_count) : 0.0;
  return (left_avg >= right_avg) ? 1.0 : -1.0;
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
  const std::vector<ConeCluster> cone_clusters = extractConeClusters(forward_points);

  const bool has_near_cone = std::any_of(
    cone_clusters.begin(),
    cone_clusters.end(),
    [this](const ConeCluster & c) {
      return c.range <= finish_detect_range_ && c.width <= max_cone_diameter_;
    });

  if (!has_near_cone) {
    if (has_seen_cones_) {
      // If an obstacle/wall is close in front after leaving the cones, stop immediately.
      if (isFrontBlocked(forward_points)) {
        finished_ = true;
        RCLCPP_INFO(
          this->get_logger(),
          "Obstacle detected within %.2f m after finish line. Stopping robot.",
          front_block_distance_);
        publishStop();
        return;
      }

      ++no_cone_count_;
      if (!crossing_finish_) {
        if (no_cone_count_ >= finish_confirm_scans_) {
          crossing_finish_ = true;
          finish_cross_start_time_ = this->now();
          RCLCPP_INFO(
            this->get_logger(),
            "No cones within %.2f m for %d scans. Driving straight for %.2f s to cross finish line.",
            finish_detect_range_,
            no_cone_count_,
            finish_cross_duration_sec_);
        }
        publishCmdVel(linear_speed_, 0.0);
        return;
      }

      const double cross_elapsed = (this->now() - finish_cross_start_time_).seconds();
      if (cross_elapsed >= finish_cross_duration_sec_) {
        finished_ = true;
        RCLCPP_INFO(
          this->get_logger(),
          "Finish line crossed (%.2f s). Stopping robot.",
          cross_elapsed);
        publishStop();
      } else {
        publishCmdVel(linear_speed_, 0.0);
      }
      return;
    }

    if (forward_points.empty()) {
      RCLCPP_INFO_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        2000,
        "Waiting for cones within %.2f m in front...",
        max_detect_range_);
      publishStop();
      return;
    }
  } else {
    has_seen_cones_ = true;
    no_cone_count_ = 0;
    crossing_finish_ = false;
  }

  double target_angle = 0.0;
  bool target_found = findConePairMidpoint(cone_clusters, forward_points, target_angle);
  if (!target_found) {
    target_found = findLargestGapCenter(forward_points, target_angle);
  }

  if (!target_found) {
    const double turn_dir = chooseWiderSideTurnDirection(*msg);
    const double fallback_angular_z = turn_dir * pivot_turn_speed_;
    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      1000,
      "Gap search failed -> rotating toward wider side (angular.z: %.2f rad/s).",
      fallback_angular_z);
    publishCmdVel(0.0, fallback_angular_z);
    return;
  }

  const double safe_target_angle = applySafetyBubbleAvoidance(forward_points, target_angle);

  if (isFrontBlocked(forward_points)) {
    const double turn_dir =
      (std::abs(safe_target_angle) >= 0.08)
      ? ((safe_target_angle > 0.0) ? 1.0 : -1.0)
      : chooseWiderSideTurnDirection(*msg);
    const double pivot_angular_z = turn_dir * pivot_turn_speed_;
    RCLCPP_INFO_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      1000,
      "Front blocked within %.2f m -> Pivot Turn (angular.z: %.2f rad/s).",
      front_block_distance_,
      pivot_angular_z);
    publishCmdVel(0.0, pivot_angular_z);
    return;
  }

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
