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
  declareParameters();
  setupRosInterfaces();

  RCLCPP_INFO(
    this->get_logger(),
    "ConeDriver initialized (range: %.2f m, min_gap: %.2f m, fov: %.2f rad, "
    "safety: %.3f m, front_stop: %.2f m, speed: %.2f m/s, kp: %.2f, finish_ticks: %d)",
    max_detect_range_, min_gap_width_, fov_half_angle_, safety_radius_,
    front_stop_dist_, base_linear_speed_, angular_kp_, finish_empty_ticks_);
}

void ConeDriver::declareParameters()
{
  scan_timeout_sec_ = declare_parameter<double>("scan_timeout_sec", scan_timeout_sec_);
  max_detect_range_ = declare_parameter<double>("max_detect_range", max_detect_range_);
  finish_detect_range_ = declare_parameter<double>("finish_detect_range", finish_detect_range_);
  fov_half_angle_ = declare_parameter<double>("fov_half_angle", fov_half_angle_);
  safety_radius_ = declare_parameter<double>("safety_radius", safety_radius_);
  cluster_distance_threshold_ =
    declare_parameter<double>("cluster_distance_threshold", cluster_distance_threshold_);
  max_cone_diameter_ = declare_parameter<double>("max_cone_diameter", max_cone_diameter_);
  min_gap_width_ = declare_parameter<double>("min_gap_width", min_gap_width_);
  min_gap_angle_ = declare_parameter<double>("min_gap_angle", min_gap_angle_);
  front_stop_dist_ = declare_parameter<double>("front_stop_dist", front_stop_dist_);
  front_stop_half_angle_ =
    declare_parameter<double>("front_stop_half_angle", front_stop_half_angle_);
  pivot_turn_speed_ = declare_parameter<double>("pivot_turn_speed", pivot_turn_speed_);
  base_linear_speed_ = declare_parameter<double>("base_linear_speed", base_linear_speed_);
  min_linear_scale_ = declare_parameter<double>("min_linear_scale", min_linear_scale_);
  angular_kp_ = declare_parameter<double>("angular_kp", angular_kp_);
  max_angular_speed_ = declare_parameter<double>("max_angular_speed", max_angular_speed_);
  finish_empty_ticks_ = declare_parameter<int>("finish_empty_ticks", finish_empty_ticks_);
  finish_cross_duration_sec_ =
    declare_parameter<double>("finish_cross_duration_sec", finish_cross_duration_sec_);
}

void ConeDriver::setupRosInterfaces()
{
  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan",
    rclcpp::SensorDataQoS(),
    std::bind(&ConeDriver::scanCallback, this, std::placeholders::_1));

  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);

  watchdog_timer_ = this->create_wall_timer(
    100ms,
    std::bind(&ConeDriver::watchdogCallback, this));
}

double ConeDriver::normalizeAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

std::pair<double, double> ConeDriver::toCartesian(const ScanPoint & point)
{
  return {point.range * std::cos(point.angle), point.range * std::sin(point.angle)};
}

double ConeDriver::effectiveBeamRange(float raw_range, double min_range, double max_range)
{
  if (std::isinf(raw_range) && raw_range > 0.0f) {
    return max_range;
  }
  if (std::isfinite(raw_range) && static_cast<double>(raw_range) >= min_range) {
    return std::min(static_cast<double>(raw_range), max_range);
  }
  return -1.0;
}

std::vector<ScanPoint> ConeDriver::extractForwardPoints(
  const sensor_msgs::msg::LaserScan & scan) const
{
  std::vector<ScanPoint> points;
  points.reserve(scan.ranges.size());
  const double min_range = std::max(static_cast<double>(scan.range_min), 0.01);
  const double max_range = std::min(static_cast<double>(scan.range_max), max_detect_range_);

  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double range = static_cast<double>(scan.ranges[i]);
    if (!std::isfinite(scan.ranges[i]) || range < min_range || range > max_range) {
      continue;
    }
    const double angle = normalizeAngle(
      static_cast<double>(scan.angle_min) +
      static_cast<double>(i) * static_cast<double>(scan.angle_increment));
    if (std::abs(angle) <= fov_half_angle_) {
      points.push_back(ScanPoint{angle, range});
    }
  }

  std::sort(
    points.begin(), points.end(),
    [](const ScanPoint & a, const ScanPoint & b) {return a.angle < b.angle;});
  return points;
}

ConeCluster ConeDriver::buildCluster(
  const std::vector<ScanPoint> & points,
  std::size_t start_idx,
  std::size_t end_idx) const
{
  double sum_x = 0.0;
  double sum_y = 0.0;
  for (std::size_t i = start_idx; i <= end_idx; ++i) {
    const auto [x, y] = toCartesian(points[i]);
    sum_x += x;
    sum_y += y;
  }

  const std::size_t count = end_idx - start_idx + 1;
  const double cx = sum_x / static_cast<double>(count);
  const double cy = sum_y / static_cast<double>(count);
  const auto [first_x, first_y] = toCartesian(points[start_idx]);
  const auto [last_x, last_y] = toCartesian(points[end_idx]);

  return ConeCluster{
    cx, cy, std::atan2(cy, cx), std::hypot(cx, cy),
    std::hypot(last_x - first_x, last_y - first_y), count};
}

std::vector<ConeCluster> ConeDriver::extractConeClusters(
  const std::vector<ScanPoint> & points) const
{
  std::vector<ConeCluster> clusters;
  if (points.empty()) {
    return clusters;
  }

  std::size_t start_idx = 0;
  auto [prev_x, prev_y] = toCartesian(points.front());

  for (std::size_t i = 1; i < points.size(); ++i) {
    const auto [x, y] = toCartesian(points[i]);
    if (std::hypot(x - prev_x, y - prev_y) > cluster_distance_threshold_) {
      clusters.push_back(buildCluster(points, start_idx, i - 1));
      start_idx = i;
    }
    prev_x = x;
    prev_y = y;
  }
  clusters.push_back(buildCluster(points, start_idx, points.size() - 1));
  return clusters;
}

bool ConeDriver::hasNearCone(const std::vector<ConeCluster> & clusters) const
{
  return std::any_of(
    clusters.begin(), clusters.end(),
    [this](const ConeCluster & cluster) {
      return cluster.range <= finish_detect_range_ && cluster.width <= max_cone_diameter_;
    });
}

void ConeDriver::findNearestConePair(
  const std::vector<ConeCluster> & clusters,
  const ConeCluster *& nearest_left,
  const ConeCluster *& nearest_right) const
{
  nearest_left = nullptr;
  nearest_right = nullptr;

  for (const auto & cluster : clusters) {
    if (cluster.x <= 0.02 || cluster.width > max_cone_diameter_) {
      continue;
    }
    if (cluster.y > 0.0 && (nearest_left == nullptr || cluster.range < nearest_left->range)) {
      nearest_left = &cluster;
    } else if (
      cluster.y < 0.0 && (nearest_right == nullptr || cluster.range < nearest_right->range))
    {
      nearest_right = &cluster;
    }
  }
}

bool ConeDriver::isMidpointBlocked(
  const std::vector<ScanPoint> & points,
  double mid_angle,
  double mid_range) const
{
  return std::any_of(
    points.begin(), points.end(),
    [mid_angle, mid_range](const ScanPoint & pt) {
      return std::abs(pt.angle - mid_angle) < 0.14 && pt.range < mid_range + 0.05;
    });
}

bool ConeDriver::findConePairMidpoint(
  const std::vector<ConeCluster> & clusters,
  const std::vector<ScanPoint> & points,
  double & target_angle,
  double & pair_angle) const
{
  const ConeCluster * nearest_left = nullptr;
  const ConeCluster * nearest_right = nullptr;
  findNearestConePair(clusters, nearest_left, nearest_right);

  if (nearest_left == nullptr || nearest_right == nullptr) {
    return false;
  }

  const double pair_width = std::hypot(
    nearest_left->x - nearest_right->x, nearest_left->y - nearest_right->y);
  if (pair_width < min_gap_width_) {
    return false;
  }

  const double mid_x = 0.5 * (nearest_left->x + nearest_right->x);
  const double mid_y = 0.5 * (nearest_left->y + nearest_right->y);
  const double mid_angle = std::atan2(mid_y, mid_x);
  if (isMidpointBlocked(points, mid_angle, std::hypot(mid_x, mid_y))) {
    return false;
  }

  target_angle = mid_angle;
  pair_angle = nearest_left->angle - nearest_right->angle;
  return true;
}

std::vector<ScanPoint> ConeDriver::addVirtualBoundaryPoints(
  const std::vector<ScanPoint> & points) const
{
  std::vector<ScanPoint> augmented;
  augmented.reserve(points.size() + 2);
  augmented.push_back(ScanPoint{-fov_half_angle_, max_detect_range_});
  augmented.insert(augmented.end(), points.begin(), points.end());
  augmented.push_back(ScanPoint{fov_half_angle_, max_detect_range_});
  return augmented;
}

double ConeDriver::computeGapScore(const ScanPoint & first, const ScanPoint & second) const
{
  const double gap_angle = second.angle - first.angle;
  if (gap_angle < min_gap_angle_) {
    return -1.0;
  }

  const auto [x1, y1] = toCartesian(first);
  const auto [x2, y2] = toCartesian(second);
  if (std::hypot(x2 - x1, y2 - y1) < min_gap_width_) {
    return -1.0;
  }

  const double mid_angle = 0.5 * (first.angle + second.angle);
  return gap_angle * std::max(0.1, std::cos(mid_angle));
}

bool ConeDriver::searchBestGapCenter(
  const std::vector<ScanPoint> & points,
  double & target_angle,
  double & best_gap_angle) const
{
  double best_score = -1.0;
  std::size_t best_idx = 0;
  bool found = false;

  for (std::size_t i = 0; i + 1 < points.size(); ++i) {
    const double score = computeGapScore(points[i], points[i + 1]);
    if (score > best_score) {
      best_score = score;
      best_idx = i;
      found = true;
    }
  }

  if (!found) {
    return false;
  }
  best_gap_angle = points[best_idx + 1].angle - points[best_idx].angle;
  target_angle = 0.5 * (points[best_idx].angle + points[best_idx + 1].angle);
  return true;
}

bool ConeDriver::findLargestGapCenter(
  const std::vector<ScanPoint> & points,
  double & target_angle,
  double & gap_angle) const
{
  if (points.empty()) {
    return false;
  }
  if (searchBestGapCenter(points, target_angle, gap_angle)) {
    return true;
  }
  return searchBestGapCenter(addVirtualBoundaryPoints(points), target_angle, gap_angle);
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
    const double bubble_half =
      (pt.range <= safety_radius_) ? M_PI_2 : std::asin(safety_radius_ / pt.range);
    const double diff = target_angle - pt.angle;
    if (std::abs(diff) < bubble_half) {
      if (diff >= 0.0) {
        push_left = std::max(push_left, bubble_half - diff);
      } else {
        push_right = std::max(push_right, bubble_half + diff);
      }
    }
  }

  return std::clamp(target_angle + push_left - push_right, -fov_half_angle_, fov_half_angle_);
}

bool ConeDriver::isFrontBlocked(const std::vector<ScanPoint> & points) const
{
  return std::any_of(
    points.begin(), points.end(),
    [this](const ScanPoint & pt) {
      return std::abs(pt.angle) <= front_stop_half_angle_ && pt.range <= front_stop_dist_;
    });
}

double ConeDriver::chooseWiderSideDirection(const sensor_msgs::msg::LaserScan & scan) const
{
  double left_sum = 0.0, right_sum = 0.0;
  int left_count = 0, right_count = 0;
  const double min_range = std::max(static_cast<double>(scan.range_min), 0.01);
  const double max_range = static_cast<double>(scan.range_max);

  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double angle = normalizeAngle(
      static_cast<double>(scan.angle_min) +
      static_cast<double>(i) * static_cast<double>(scan.angle_increment));
    const double eff_range = effectiveBeamRange(scan.ranges[i], min_range, max_range);
    if (eff_range < 0.0 || std::abs(angle) > fov_half_angle_ || std::abs(angle) < 1e-4) {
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

void ConeDriver::handleFinishLineState(const std::vector<ScanPoint> & forward_points)
{
  if (isFrontBlocked(forward_points)) {
    finished_ = true;
    RCLCPP_INFO(get_logger(), "Obstacle within %.2f m after finish line. Stopping.", front_stop_dist_);
    publishStop();
    return;
  }

  ++empty_cone_ticks_;
  if (!crossing_finish_) {
    if (empty_cone_ticks_ >= finish_empty_ticks_) {
      crossing_finish_ = true;
      finish_cross_start_time_ = this->now();
      RCLCPP_INFO(get_logger(), "No cones for %d ticks. Crossing finish line.", empty_cone_ticks_);
    }
    publishCmdVel(base_linear_speed_, 0.0);
    return;
  }

  const double elapsed = (this->now() - finish_cross_start_time_).seconds();
  if (elapsed >= finish_cross_duration_sec_) {
    finished_ = true;
    RCLCPP_INFO(get_logger(), "Finish line crossed (%.2f s). Stopping robot.", elapsed);
    publishStop();
  } else {
    publishCmdVel(base_linear_speed_, 0.0);
  }
}

void ConeDriver::executePivotTurn(
  double safe_angle,
  const sensor_msgs::msg::LaserScan & scan)
{
  const double direction =
    (std::abs(safe_angle) >= 0.08)
    ? ((safe_angle > 0.0) ? 1.0 : -1.0)
    : chooseWiderSideDirection(scan);
  const double angular_z = direction * pivot_turn_speed_;

  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 1000,
    "Front blocked within %.2f m -> Pivot Turn (%.2f rad/s).", front_stop_dist_, angular_z);
  publishCmdVel(0.0, angular_z);
}

void ConeDriver::executeDriveCommand(double safe_angle)
{
  const double angular_z = std::clamp(
    angular_kp_ * safe_angle, -max_angular_speed_, max_angular_speed_);
  const double linear_x =
    base_linear_speed_ * std::max(min_linear_scale_, std::cos(safe_angle));
  publishCmdVel(linear_x, angular_z);
}

bool ConeDriver::updateFinishState(
  const std::vector<ConeCluster> & clusters,
  const std::vector<ScanPoint> & forward_points)
{
  if (!hasNearCone(clusters)) {
    if (has_seen_cones_) {
      handleFinishLineState(forward_points);
      return true;
    }
    if (forward_points.empty()) {
      publishCmdVel(base_linear_speed_, 0.0);
      return true;
    }
    return false;
  }

  has_seen_cones_ = true;
  empty_cone_ticks_ = 0;
  crossing_finish_ = false;
  return false;
}

void ConeDriver::steerFromScan(
  const std::vector<ConeCluster> & clusters,
  const std::vector<ScanPoint> & forward_points,
  const sensor_msgs::msg::LaserScan & scan)
{
  double pair_target = 0.0, pair_angle = 0.0;
  double gap_target = 0.0, gap_angle = 0.0;
  const bool has_pair =
    findConePairMidpoint(clusters, forward_points, pair_target, pair_angle);
  const bool has_gap = findLargestGapCenter(forward_points, gap_target, gap_angle);

  if (!has_pair && !has_gap) {
    publishCmdVel(0.0, chooseWiderSideDirection(scan) * pivot_turn_speed_);
    return;
  }

  // Reject a narrow front outer-wall cone pair when a much wider S-curve exit exists.
  const bool use_pair = has_pair && (!has_gap || pair_angle >= 0.75 * gap_angle);
  const double target_angle = use_pair ? pair_target : gap_target;
  const double safe_angle = applySafetyBubbleAvoidance(forward_points, target_angle);

  if (isFrontBlocked(forward_points)) {
    executePivotTurn(safe_angle, scan);
  } else {
    executeDriveCommand(safe_angle);
  }
}

void ConeDriver::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan_msg)
{
  last_scan_time_ = this->now();
  scan_received_ = true;
  if (timed_out_) {
    RCLCPP_INFO(get_logger(), "/scan recovered.");
    timed_out_ = false;
  }
  if (finished_) {
    publishStop();
    return;
  }

  const std::vector<ScanPoint> forward_points = extractForwardPoints(*scan_msg);
  const std::vector<ConeCluster> cone_clusters = extractConeClusters(forward_points);
  if (updateFinishState(cone_clusters, forward_points)) {
    return;
  }
  steerFromScan(cone_clusters, forward_points, *scan_msg);
}

void ConeDriver::watchdogCallback()
{
  if (!scan_received_) {
    return;
  }
  const double elapsed = (this->now() - last_scan_time_).seconds();
  if (elapsed > scan_timeout_sec_) {
    if (!timed_out_) {
      RCLCPP_WARN(
        get_logger(), "/scan timeout (%.2f s > %.2f s). Stopping robot.",
        elapsed, scan_timeout_sec_);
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
