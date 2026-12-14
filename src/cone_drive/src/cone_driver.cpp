#include "cone_drive/cone_driver.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace cone_drive
{

using namespace std::chrono_literals;

// ============================================================================
// [Section 1] 노드 초기화 및 ROS 2 파라미터·인터페이스 설정
// - 주행 상수를 ROS 2 파라미터로 선언해 재빌드 없이 현장 튜닝을 지원한다.
// - /scan(SensorDataQoS), /odom 구독 및 /cmd_vel(TwistStamped) 발행,
//   100ms 주기의 /scan 타임아웃 워치독 타이머를 등록한다.
// ============================================================================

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
  recovery_search_range_ =
    declare_parameter<double>("recovery_search_range", recovery_search_range_);
  fov_half_angle_ = declare_parameter<double>("fov_half_angle", fov_half_angle_);
  max_fov_boost_ = declare_parameter<double>("max_fov_boost", max_fov_boost_);
  safety_radius_ = declare_parameter<double>("safety_radius", safety_radius_);
  cluster_distance_threshold_ =
    declare_parameter<double>("cluster_distance_threshold", cluster_distance_threshold_);
  max_cone_diameter_ = declare_parameter<double>("max_cone_diameter", max_cone_diameter_);
  min_gap_width_ = declare_parameter<double>("min_gap_width", min_gap_width_);
  min_gap_angle_ = declare_parameter<double>("min_gap_angle", min_gap_angle_);
  cone_continuity_weight_ =
    declare_parameter<double>("cone_continuity_weight", cone_continuity_weight_);
  front_stop_dist_ = declare_parameter<double>("front_stop_dist", front_stop_dist_);
  front_stop_half_angle_ =
    declare_parameter<double>("front_stop_half_angle", front_stop_half_angle_);
  pivot_turn_speed_ = declare_parameter<double>("pivot_turn_speed", pivot_turn_speed_);
  base_linear_speed_ = declare_parameter<double>("base_linear_speed", base_linear_speed_);
  min_linear_scale_ = declare_parameter<double>("min_linear_scale", min_linear_scale_);
  angular_kp_ = declare_parameter<double>("angular_kp", angular_kp_);
  angular_kd_ = declare_parameter<double>("angular_kd", angular_kd_);
  max_angular_speed_ = declare_parameter<double>("max_angular_speed", max_angular_speed_);
  enable_high_freq_control_ =
    declare_parameter<bool>("enable_high_freq_control", enable_high_freq_control_);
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

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom",
    10,
    std::bind(&ConeDriver::odomCallback, this, std::placeholders::_1));

  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);

  control_timer_ = this->create_wall_timer(
    50ms,
    std::bind(&ConeDriver::controlTimerCallback, this));

  watchdog_timer_ = this->create_wall_timer(
    100ms,
    std::bind(&ConeDriver::watchdogCallback, this));
}

// ============================================================================
// [Section 2] Odometry 기반 시야각 보정 및 좌표/각도 유틸리티
// - /odom 자세에서 최근 주행 방향 대비 틀어짐(turn_deviation_)을 계산한다.
// - 극좌표 -> 직교좌표 변환, 각도 [-pi, pi] 정규화, 유효 빔 거리 환산을 수행한다.
// ============================================================================

void ConeDriver::odomCallback(const nav_msgs::msg::Odometry::SharedPtr odom_msg)
{
  const auto & q = odom_msg->pose.pose.orientation;
  const double yaw = std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));

  if (!odom_received_) {
    avg_yaw_ = yaw;
    odom_received_ = true;
  }
  current_yaw_ = yaw;
  const double delta = normalizeAngle(yaw - avg_yaw_);
  avg_yaw_ = normalizeAngle(avg_yaw_ + 0.04 * delta);
  turn_deviation_ = normalizeAngle(yaw - avg_yaw_);
}

// max_fov_boost_ > 0 일 때 회전 반대편 시야각을 동적으로 확장한다.
void ConeDriver::computeFovBounds(double & min_fov, double & max_fov) const
{
  const double boost = std::min(std::abs(turn_deviation_), max_fov_boost_);
  constexpr double kMaxLimit = 2.09;  // 120 deg max
  constexpr double kMinLimit = 1.05;  // 60 deg min

  if (turn_deviation_ < -0.10) {
    max_fov = std::min(kMaxLimit, fov_half_angle_ + boost);
    min_fov = -std::max(kMinLimit, fov_half_angle_ - 0.5 * boost);
  } else if (turn_deviation_ > 0.10) {
    min_fov = -std::min(kMaxLimit, fov_half_angle_ + boost);
    max_fov = std::max(kMinLimit, fov_half_angle_ - 0.5 * boost);
  } else {
    min_fov = -fov_half_angle_;
    max_fov = fov_half_angle_;
  }
}

double ConeDriver::normalizeAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

std::pair<double, double> ConeDriver::toCartesian(const ScanPoint & point)
{
  return {point.range * std::cos(point.angle), point.range * std::sin(point.angle)};
}

// +Inf(개방 공간)는 max_range로 환산하고, NaN/범위 미만 빔은 -1.0으로 무효 처리한다.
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

// ============================================================================
// [Section 3] LiDAR 전처리 및 유클리드 거리 기반 콘 군집화
// - 지정 각도·거리 범위 내 유효 스캔 점을 추출하고 각도 오름차순으로 정렬한다.
// - 인접 점 간 거리가 cluster_distance_threshold_ 이내면 하나의 콘 군집으로 묶고,
//   폭(width)이 max_cone_diameter_ 이하인 군집만 실제 콘으로 인정한다.
// ============================================================================

std::vector<ScanPoint> ConeDriver::extractPointsInSector(
  const sensor_msgs::msg::LaserScan & scan,
  double min_angle,
  double max_angle,
  double max_range) const
{
  std::vector<ScanPoint> points;
  points.reserve(scan.ranges.size());
  const double min_r = std::max(static_cast<double>(scan.range_min), 0.01);
  const double max_r = std::min(static_cast<double>(scan.range_max), max_range);

  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double range = static_cast<double>(scan.ranges[i]);
    if (!std::isfinite(scan.ranges[i]) || range < min_r || range > max_r) {
      continue;
    }
    const double angle = normalizeAngle(
      static_cast<double>(scan.angle_min) +
      static_cast<double>(i) * static_cast<double>(scan.angle_increment));
    if (angle >= min_angle && angle <= max_angle) {
      points.push_back(ScanPoint{angle, range});
    }
  }

  std::sort(
    points.begin(), points.end(),
    [](const ScanPoint & a, const ScanPoint & b) {return a.angle < b.angle;});
  return points;
}

std::vector<ScanPoint> ConeDriver::extractForwardPoints(
  const sensor_msgs::msg::LaserScan & scan) const
{
  double min_fov = -fov_half_angle_, max_fov = fov_half_angle_;
  computeFovBounds(min_fov, max_fov);
  return extractPointsInSector(scan, min_fov, max_fov, max_detect_range_);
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

// 벽체·수납함(width > max_cone_diameter_)을 제외하고 근접 콘 존재 여부를 판정한다.
bool ConeDriver::hasNearCone(const std::vector<ConeCluster> & clusters) const
{
  return std::any_of(
    clusters.begin(), clusters.end(),
    [this](const ConeCluster & cluster) {
      return cluster.range <= finish_detect_range_ && cluster.width <= max_cone_diameter_;
    });
}

// ============================================================================
// [Section 4] 좌·우 콘 쌍 중점 탐색 (군집 페어링 보조 로직)
// - 가장 가까운 좌측(y > 0)·우측(y < 0) 콘과 전방 다음 벽 콘을 짝지어
//   두 벽 그룹의 중점 방향을 계산한다.
// ============================================================================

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

const ConeCluster * ConeDriver::findNextWallCone(
  const std::vector<ConeCluster> & clusters,
  const ConeCluster * base_cone,
  const ConeCluster * exclude_a,
  const ConeCluster * exclude_b) const
{
  const ConeCluster * next_cone = nullptr;
  double best_dist = max_detect_range_;

  for (const auto & cluster : clusters) {
    if (&cluster == base_cone || &cluster == exclude_a || &cluster == exclude_b) {
      continue;
    }
    if (cluster.width > max_cone_diameter_ || cluster.x <= base_cone->x + 0.05) {
      continue;
    }
    const double dist = std::hypot(cluster.x - base_cone->x, cluster.y - base_cone->y);
    if (dist < best_dist) {
      best_dist = dist;
      next_cone = &cluster;
    }
  }
  return next_cone;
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
  const ConeCluster * left_near = nullptr;
  const ConeCluster * right_near = nullptr;
  findNearestConePair(clusters, left_near, right_near);
  if (left_near == nullptr || right_near == nullptr) {
    return false;
  }

  const double pair_width =
    std::hypot(left_near->x - right_near->x, left_near->y - right_near->y);
  if (pair_width < min_gap_width_) {
    return false;
  }

  const ConeCluster * left_next = findNextWallCone(clusters, left_near, right_near, nullptr);
  const ConeCluster * right_next = findNextWallCone(clusters, right_near, left_near, left_next);

  const double lx = left_next ? 0.5 * (left_near->x + left_next->x) : left_near->x;
  const double ly = left_next ? 0.5 * (left_near->y + left_next->y) : left_near->y;
  const double rx = right_next ? 0.5 * (right_near->x + right_next->x) : right_near->x;
  const double ry = right_next ? 0.5 * (right_near->y + right_next->y) : right_near->y;

  const double mid_x = 0.5 * (lx + rx);
  const double mid_y = 0.5 * (ly + ry);
  const double mid_angle = std::atan2(mid_y, mid_x);
  if (isMidpointBlocked(points, mid_angle, std::hypot(mid_x, mid_y))) {
    return false;
  }

  target_angle = mid_angle;
  pair_angle = left_near->angle - right_near->angle;
  return true;
}

// ============================================================================
// [Section 5] Follow-The-Gap 최대 통과 틈 탐색 (깊이·콘 연속성 가중치)
// - 실제 콘 사이 틈을 1순위로 탐색하고, 없을 때만 시야 좌우 끝 가상 경계점을 사용한다.
// - 최소 통과 폭(min_gap_width_)으로 같은 벽 콘 사이 탈출을 차단한다.
// - 각 틈의 점수 = 각도 폭 * 개방 깊이 * 전방 콘 연속성 보너스 * 정면 가중치.
// ============================================================================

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

// 스캔당 1회만 전체 빔의 (각도, 개방 깊이)를 미리 계산·정렬해 틈 탐색 연산 지연을 없앤다.
std::vector<ScanPoint> ConeDriver::extractBeamDepths(
  const sensor_msgs::msg::LaserScan & scan) const
{
  std::vector<ScanPoint> depths;
  depths.reserve(scan.ranges.size());
  const double min_r = std::max(static_cast<double>(scan.range_min), 0.01);
  const double max_r = std::min(static_cast<double>(scan.range_max), 2.0);

  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double eff_r = effectiveBeamRange(scan.ranges[i], min_r, max_r);
    if (eff_r <= 0.0) {
      continue;
    }
    const double angle = normalizeAngle(
      static_cast<double>(scan.angle_min) +
      static_cast<double>(i) * static_cast<double>(scan.angle_increment));
    depths.push_back(ScanPoint{angle, eff_r});
  }

  std::sort(
    depths.begin(), depths.end(),
    [](const ScanPoint & a, const ScanPoint & b) {return a.angle < b.angle;});
  return depths;
}

// 미리 정렬된 beam_depths에서 이진 탐색으로 구간 평균 개방 깊이를 빠르게 계산한다.
double ConeDriver::computeGapDepth(
  const std::vector<ScanPoint> & beam_depths,
  double start_angle,
  double end_angle) const
{
  auto it = std::upper_bound(
    beam_depths.begin(), beam_depths.end(), start_angle,
    [](double val, const ScanPoint & pt) {return val < pt.angle;});

  double depth_sum = 0.0;
  int count = 0;
  for (; it != beam_depths.end() && it->angle < end_angle; ++it) {
    depth_sum += it->range;
    ++count;
  }
  return (count > 0) ? (depth_sum / static_cast<double>(count)) : max_detect_range_;
}

// 후보 틈 방향(±35 deg) 너머에 이어진 유효 콘 군집 개수를 세어 빈 방 탈출을 방지한다.
int ConeDriver::countConesAlongAngle(
  const std::vector<ConeCluster> & wide_clusters,
  double center_angle) const
{
  constexpr double kSectorHalfAngle = 0.61;  // +-35 deg
  int count = 0;
  for (const auto & cluster : wide_clusters) {
    if (cluster.width > max_cone_diameter_ || cluster.range < 0.35) {
      continue;
    }
    if (std::abs(normalizeAngle(cluster.angle - center_angle)) <= kSectorHalfAngle) {
      ++count;
    }
  }
  return std::min(count, 4);
}

double ConeDriver::computeGapScore(
  const ScanPoint & first,
  const ScanPoint & second,
  const std::vector<ScanPoint> & beam_depths,
  const std::vector<ConeCluster> & wide_clusters) const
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

  const double depth = computeGapDepth(beam_depths, first.angle, second.angle);
  const double mid_angle = 0.5 * (first.angle + second.angle);
  const int cones_ahead = countConesAlongAngle(wide_clusters, mid_angle);
  const double cone_bonus = 1.0 + cone_continuity_weight_ * static_cast<double>(cones_ahead);
  const double forward_weight = std::max(0.45, std::cos(mid_angle));
  const double center_bonus = (first.angle < 0.0 && second.angle > 0.0) ? 1.20 : 1.0;
  return gap_angle * depth * cone_bonus * forward_weight * center_bonus;
}

bool ConeDriver::searchBestGapCenter(
  const std::vector<ScanPoint> & points,
  const std::vector<ScanPoint> & beam_depths,
  const std::vector<ConeCluster> & wide_clusters,
  double & target_angle,
  double & best_gap_angle) const
{
  double best_score = -1.0;
  std::size_t best_idx = 0;
  bool found = false;

  for (std::size_t i = 0; i + 1 < points.size(); ++i) {
    const double score = computeGapScore(points[i], points[i + 1], beam_depths, wide_clusters);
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
  const sensor_msgs::msg::LaserScan & scan,
  double & target_angle,
  double & gap_angle) const
{
  if (points.empty()) {
    return false;
  }
  const std::vector<ScanPoint> beam_depths = extractBeamDepths(scan);
  const std::vector<ScanPoint> wide_pts =
    extractPointsInSector(scan, -2.1, 2.1, recovery_search_range_);
  const std::vector<ConeCluster> wide_clusters = extractConeClusters(wide_pts);

  if (searchBestGapCenter(points, beam_depths, wide_clusters, target_angle, gap_angle)) {
    return true;
  }
  return searchBestGapCenter(
    addVirtualBoundaryPoints(points), beam_depths, wide_clusters, target_angle, gap_angle);
}

// ============================================================================
// [Section 6] 안전 버블 회피, 정면 막힘 감지 및 복구 회전 방향 결정
// - 터틀봇3 버거 전폭(17.8cm)을 고려한 safety_radius_ 안전 버블로 인코너 충돌을 회피한다.
// - 정면 막힘 또는 경로 유실 시 콘 군집이 더 많은 쪽(동률 시 개방 공간 쪽)으로 회전한다.
// ============================================================================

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

  double min_fov = -fov_half_angle_, max_fov = fov_half_angle_;
  computeFovBounds(min_fov, max_fov);
  return std::clamp(target_angle + push_left - push_right, min_fov, max_fov);
}

bool ConeDriver::isFrontBlocked(
  const std::vector<ScanPoint> & points,
  double threshold_dist) const
{
  return std::any_of(
    points.begin(), points.end(),
    [this, threshold_dist](const ScanPoint & pt) {
      return std::abs(pt.angle) <= front_stop_half_angle_ && pt.range <= threshold_dist;
    });
}

// 좌·우 ±20~150 deg 구간의 평균 LiDAR 거리를 비교해 더 넓게 열린 방향(+1/-1)을 반환한다.
double ConeDriver::chooseWiderSideDirection(const sensor_msgs::msg::LaserScan & scan) const
{
  double left_sum = 0.0, right_sum = 0.0;
  int left_count = 0, right_count = 0;
  const double min_range = std::max(static_cast<double>(scan.range_min), 0.01);
  const double max_range = static_cast<double>(scan.range_max);
  constexpr double kWideTurnSearchAngle = 2.62;  // 150 deg for V-turn exits

  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double angle = normalizeAngle(
      static_cast<double>(scan.angle_min) +
      static_cast<double>(i) * static_cast<double>(scan.angle_increment));
    const double eff_range = effectiveBeamRange(scan.ranges[i], min_range, max_range);
    if (eff_range < 0.0 || std::abs(angle) > kWideTurnSearchAngle || std::abs(angle) < 0.35) {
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

// ±160 deg 반경 내 유효 콘 군집 수를 좌·우 비교해 코스가 이어진 방향을 선택한다.
double ConeDriver::chooseConeDenseDirection(const sensor_msgs::msg::LaserScan & scan) const
{
  constexpr double kSearchHalfAngle = 2.79;  // 160 deg
  const std::vector<ScanPoint> wide_points =
    extractPointsInSector(scan, -kSearchHalfAngle, kSearchHalfAngle, recovery_search_range_);
  const std::vector<ConeCluster> clusters = extractConeClusters(wide_points);

  int left_cones = 0;
  int right_cones = 0;
  for (const auto & cluster : clusters) {
    if (cluster.width > max_cone_diameter_ || std::abs(cluster.angle) < 0.15) {
      continue;
    }
    if (cluster.angle > 0.0) {
      ++left_cones;
    } else {
      ++right_cones;
    }
  }

  if (left_cones != right_cones) {
    return (left_cones > right_cones) ? 1.0 : -1.0;
  }
  return chooseWiderSideDirection(scan);
}

// ============================================================================
// [Section 7] 도착선 통과 판정 및 주행/제자리 회전 제어
// - 콘 통과 후 미검출이 finish_empty_ticks_ 이상 이어지면 짧게 직진해 도착선을 넘고 정지한다.
// - 정면 막힘 시 Pivot Turn 방향을 잠그고 4cm 히스테리시스로 떨림 없이 회전한다.
// - 일반 주행 시 조향각 저역 필터와 cos 감속을 적용해 급커브 충돌을 방지한다.
// ============================================================================

void ConeDriver::handleFinishLineState(const std::vector<ScanPoint> & forward_points)
{
  if (isFrontBlocked(forward_points, front_stop_dist_)) {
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
  (void)safe_angle;
  has_drive_target_ = false;
  smoothed_angle_ = 0.0;
  prev_angle_ = 0.0;
  if (!in_pivot_turn_) {
    in_pivot_turn_ = true;
    pivot_direction_ = chooseConeDenseDirection(scan);
  }
  const double angular_z = pivot_direction_ * pivot_turn_speed_;

  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 1000,
    "Front blocked within %.2f m -> Pivot Turn (%.2f rad/s).",
    front_stop_dist_, angular_z);
  publishCmdVel(0.0, angular_z);
}

void ConeDriver::executeDriveCommand(double safe_angle)
{
  in_pivot_turn_ = false;
  // 직선 구간 미세 흔들림(±4 deg 이내)을 제거하고 PD 제어로 좌우 진동을 억제한다.
  constexpr double kStraightDeadband = 0.07;
  smoothed_angle_ = (std::abs(safe_angle) < kStraightDeadband) ? 0.0 : safe_angle;
  const double angle_delta = smoothed_angle_ - prev_angle_;
  prev_angle_ = smoothed_angle_;

  const double raw_angular = angular_kp_ * smoothed_angle_ + angular_kd_ * angle_delta;
  const double angular_z = std::clamp(raw_angular, -max_angular_speed_, max_angular_speed_);
  // 완만한 선형 감속 곡선으로 커브 탈출 속도를 극대화한다.
  const double linear_scale =
    std::max(min_linear_scale_, 1.0 - 0.55 * (std::abs(smoothed_angle_) / fov_half_angle_));
  publishCmdVel(base_linear_speed_ * linear_scale, angular_z);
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
  (void)clusters;
  double target_angle = 0.0;
  double gap_angle = 0.0;
  if (!findLargestGapCenter(forward_points, scan, target_angle, gap_angle)) {
    has_drive_target_ = false;
    const double angular_z = chooseConeDenseDirection(scan) * pivot_turn_speed_;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Path not found -> rotating toward denser cone clusters (%.2f rad/s).", angular_z);
    publishCmdVel(0.0, angular_z);
    return;
  }

  const double safe_angle = applySafetyBubbleAvoidance(forward_points, target_angle);
  const double block_thresh = in_pivot_turn_ ? (front_stop_dist_ + 0.02) : front_stop_dist_;
  if (isFrontBlocked(forward_points, block_thresh)) {
    executePivotTurn(safe_angle, scan);
  } else {
    latest_safe_angle_ = safe_angle;
    target_capture_yaw_ = current_yaw_;
    has_drive_target_ = true;
    executeDriveCommand(safe_angle);
  }
}

// ============================================================================
// [Section 8] 메인 콜백, 고주파 제어 루프, 워치독 타임아웃 및 속도 명령 발행
// - 매 /scan 수신마다 전처리 -> 군집화 -> 도착선 판정 -> 조향 제어 파이프라인을 실행한다.
// - /scan 사이(0.2s)에도 20Hz(50ms)로 /odom yaw 변화량을 반영해 실시간 조향을 보정한다.
// - /scan이 scan_timeout_sec_ 이상 끊기면 안전 정지 명령을 발행한다.
// ============================================================================

void ConeDriver::controlTimerCallback()
{
  if (!enable_high_freq_control_ || !scan_received_ || timed_out_ ||
    finished_ || in_pivot_turn_ || crossing_finish_ || !has_drive_target_)
  {
    return;
  }
  const double yaw_rotated =
    odom_received_ ? normalizeAngle(current_yaw_ - target_capture_yaw_) : 0.0;
  const double live_angle = normalizeAngle(latest_safe_angle_ - yaw_rotated);
  executeDriveCommand(live_angle);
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
    has_drive_target_ = false;
    publishStop();
    return;
  }

  const std::vector<ScanPoint> forward_points = extractForwardPoints(*scan_msg);
  const std::vector<ConeCluster> cone_clusters = extractConeClusters(forward_points);
  if (updateFinishState(cone_clusters, forward_points)) {
    has_drive_target_ = false;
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
