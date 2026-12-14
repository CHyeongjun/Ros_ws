#ifndef CONE_DRIVE__CONE_DRIVER_HPP_
#define CONE_DRIVE__CONE_DRIVER_HPP_

#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

namespace cone_drive
{

// 전처리된 단일 LiDAR 스캔 점 (로봇 전방 기준 극좌표)
struct ScanPoint
{
  double angle;  // 정규화된 각도 [-pi, pi] (rad, +좌측 / -우측)
  double range;  // 거리 (m)
};

// 유클리드 거리 기반으로 군집화된 개별 장애물(콘 후보) 정보
struct ConeCluster
{
  double x;                 // 군집 중심 X 좌표 (전방, m)
  double y;                 // 군집 중심 Y 좌표 (+좌측 / -우측, m)
  double angle;             // 군집 중심 방향각 (rad)
  double range;             // 로봇 중심으로부터 군집 중심까지 거리 (m)
  double width;             // 군집 양 끝점 간 폭 (m, 벽체 필터링에 사용)
  std::size_t point_count;  // 군집에 포함된 스캔 점 개수
};

class ConeDriver : public rclcpp::Node
{
public:
  explicit ConeDriver(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // =========================================================================
  // [Section 1] 노드 초기화 및 ROS 2 파라미터·인터페이스 설정
  // =========================================================================
  void declareParameters();
  void setupRosInterfaces();

  // =========================================================================
  // [Section 2] Odometry 기반 시야각 보정 및 좌표/각도 유틸리티
  // =========================================================================
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr odom_msg);
  void computeFovBounds(double & min_fov, double & max_fov) const;
  static double normalizeAngle(double angle);
  static std::pair<double, double> toCartesian(const ScanPoint & point);
  static double effectiveBeamRange(float raw_range, double min_range, double max_range);

  // =========================================================================
  // [Section 3] LiDAR 전처리 및 유클리드 거리 기반 콘 군집화
  // =========================================================================
  std::vector<ScanPoint> extractPointsInSector(
    const sensor_msgs::msg::LaserScan & scan,
    double min_angle,
    double max_angle,
    double max_range) const;
  std::vector<ScanPoint> extractForwardPoints(
    const sensor_msgs::msg::LaserScan & scan) const;
  ConeCluster buildCluster(
    const std::vector<ScanPoint> & points,
    std::size_t start_idx,
    std::size_t end_idx) const;
  std::vector<ConeCluster> extractConeClusters(
    const std::vector<ScanPoint> & points) const;
  bool hasNearCone(const std::vector<ConeCluster> & clusters) const;

  // =========================================================================
  // [Section 4] 좌·우 콘 쌍 중점 탐색 (군집 페어링 보조 로직)
  // =========================================================================
  void findNearestConePair(
    const std::vector<ConeCluster> & clusters,
    const ConeCluster *& nearest_left,
    const ConeCluster *& nearest_right) const;
  const ConeCluster * findNextWallCone(
    const std::vector<ConeCluster> & clusters,
    const ConeCluster * base_cone,
    const ConeCluster * exclude_a,
    const ConeCluster * exclude_b) const;
  bool isMidpointBlocked(
    const std::vector<ScanPoint> & points,
    double mid_angle,
    double mid_range) const;
  bool findConePairMidpoint(
    const std::vector<ConeCluster> & clusters,
    const std::vector<ScanPoint> & points,
    double & target_angle,
    double & pair_angle) const;

  // =========================================================================
  // [Section 5] Follow-The-Gap 최대 통과 틈 탐색 (깊이·콘 연속성 가중치)
  // =========================================================================
  std::vector<ScanPoint> addVirtualBoundaryPoints(
    const std::vector<ScanPoint> & points) const;
  std::vector<ScanPoint> extractBeamDepths(
    const sensor_msgs::msg::LaserScan & scan) const;
  double computeGapDepth(
    const std::vector<ScanPoint> & beam_depths,
    double start_angle,
    double end_angle) const;
  int countConesAlongAngle(
    const std::vector<ConeCluster> & wide_clusters,
    double center_angle) const;
  double computeGapScore(
    const ScanPoint & first,
    const ScanPoint & second,
    const std::vector<ScanPoint> & beam_depths,
    const std::vector<ConeCluster> & wide_clusters) const;
  bool searchBestGapCenter(
    const std::vector<ScanPoint> & points,
    const std::vector<ScanPoint> & beam_depths,
    const std::vector<ConeCluster> & wide_clusters,
    double & target_angle,
    double & best_gap_angle) const;
  bool findLargestGapCenter(
    const std::vector<ScanPoint> & points,
    const sensor_msgs::msg::LaserScan & scan,
    double & target_angle,
    double & gap_angle) const;

  // =========================================================================
  // [Section 6] 안전 버블 회피, 정면 막힘 감지 및 복구 회전 방향 결정
  // =========================================================================
  double applySafetyBubbleAvoidance(
    const std::vector<ScanPoint> & points,
    double target_angle) const;
  bool isFrontBlocked(
    const std::vector<ScanPoint> & points,
    double threshold_dist) const;
  double chooseWiderSideDirection(
    const sensor_msgs::msg::LaserScan & scan) const;
  double chooseConeDenseDirection(
    const sensor_msgs::msg::LaserScan & scan) const;

  // =========================================================================
  // [Section 7] 도착선 통과 판정 및 주행/제자리 회전 제어
  // =========================================================================
  bool updateFinishState(
    const std::vector<ConeCluster> & clusters,
    const std::vector<ScanPoint> & forward_points);
  void handleFinishLineState(const std::vector<ScanPoint> & forward_points);
  void steerFromScan(
    const std::vector<ConeCluster> & clusters,
    const std::vector<ScanPoint> & forward_points,
    const sensor_msgs::msg::LaserScan & scan);
  void executePivotTurn(
    double safe_angle,
    const sensor_msgs::msg::LaserScan & scan);
  void executeDriveCommand(double safe_angle);

  // =========================================================================
  // [Section 8] 메인 콜백, 고주파 제어 루프, 워치독 타임아웃 및 속도 명령 발행
  // =========================================================================
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan_msg);
  void controlTimerCallback();
  void watchdogCallback();
  void publishCmdVel(double linear_x, double angular_z);
  void publishStop();

  // --- ROS 2 통신 핸들 ---
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  // --- 런타임 상태 변수 ---
  rclcpp::Time last_scan_time_;
  bool scan_received_{false};
  bool timed_out_{false};
  bool odom_received_{false};
  double current_yaw_{0.0};
  double avg_yaw_{0.0};
  double turn_deviation_{0.0};

  bool has_seen_cones_{false};
  bool crossing_finish_{false};
  bool finished_{false};
  int empty_cone_ticks_{0};
  rclcpp::Time finish_cross_start_time_;
  bool in_pivot_turn_{false};
  double pivot_direction_{1.0};
  double smoothed_angle_{0.0};
  double prev_angle_{0.0};
  bool has_drive_target_{false};
  double latest_safe_angle_{0.0};
  double target_capture_yaw_{0.0};

  // --- ROS 2 주행 파라미터 (실행 시 --ros-args -p 로 즉시 튜닝 가능) ---
  double scan_timeout_sec_{0.50};            // /scan 미수신 정지 타임아웃 (s)
  double max_detect_range_{0.55};            // 주행용 전방 콘 인식 거리 (m)
  double finish_detect_range_{0.55};         // 도착선 판정용 근접 콘 감지 거리 (m)
  double recovery_search_range_{1.50};       // 복구 회전·콘 연속성 탐색 반경 (m)
  double fov_half_angle_{1.65};              // 전방 시야 반각 (rad, 약 95 deg)
  double max_fov_boost_{0.0};                // 회전 편차 기반 비대칭 시야 확장폭 (rad)
  double safety_radius_{0.155};              // 인코너 안전 버블 반경 (m, 버거 반폭 + 여유)
  double cluster_distance_threshold_{0.12};  // 동일 콘 군집화 최대 점 간격 (m)
  double max_cone_diameter_{0.25};           // 유효 콘 최대 폭 (m, 초과 시 벽체로 간주)
  double min_gap_width_{0.28};               // 통과 가능한 최소 틈 직선 폭 (m)
  double min_gap_angle_{0.35};               // 통과 가능한 최소 틈 각도 (rad, 약 20 deg)
  double cone_continuity_weight_{0.30};      // 전방 콘 연속성 보너스 가중치
  double front_stop_dist_{0.23};             // 정면 막힘 Pivot Turn 진입 거리 (m)
  double front_stop_half_angle_{0.52};       // 정면 막힘 판정 반각 (rad, 약 30 deg)
  double pivot_turn_speed_{2.00};            // 제자리 회전 각속도 (rad/s)
  double base_linear_speed_{0.22};           // 터틀봇3 버거 최대 직진 선속도 (m/s)
  double min_linear_scale_{0.35};            // 급커브 시 최소 선속도 비율
  double angular_kp_{2.4};                   // 조향 비례 제어 게인 (P gain)
  double angular_kd_{0.35};                  // 조향 미분 감쇠 게인 (D gain, 좌우 진동 억제)
  double max_angular_speed_{2.84};           // 터틀봇3 버거 최대 각속도 제한 (rad/s)
  bool enable_high_freq_control_{true};      // 20Hz /odom 보간 제어 루프 활성화 여부
  int finish_empty_ticks_{3};                // 도착선 통과 판정 연속 미검출 스캔 수
  double finish_cross_duration_sec_{0.15};   // 도착선 통과 확정 후 추가 직진 시간 (s)
};

}  // namespace cone_drive

#endif  // CONE_DRIVE__CONE_DRIVER_HPP_
