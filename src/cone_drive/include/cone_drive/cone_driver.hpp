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

struct ScanPoint
{
  double angle;
  double range;
};

struct ConeCluster
{
  double x;
  double y;
  double angle;
  double range;
  double width;
  std::size_t point_count;
};

class ConeDriver : public rclcpp::Node
{
public:
  explicit ConeDriver(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void declareParameters();
  void setupRosInterfaces();

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan_msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr odom_msg);
  void watchdogCallback();

  void computeFovBounds(double & min_fov, double & max_fov) const;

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

  std::vector<ScanPoint> addVirtualBoundaryPoints(
    const std::vector<ScanPoint> & points) const;
  double computeGapDepth(
    const sensor_msgs::msg::LaserScan & scan,
    double start_angle,
    double end_angle) const;
  int countConesAlongAngle(
    const std::vector<ConeCluster> & wide_clusters,
    double center_angle) const;
  double computeGapScore(
    const ScanPoint & first,
    const ScanPoint & second,
    const sensor_msgs::msg::LaserScan & scan,
    const std::vector<ConeCluster> & wide_clusters) const;
  bool searchBestGapCenter(
    const std::vector<ScanPoint> & points,
    const sensor_msgs::msg::LaserScan & scan,
    const std::vector<ConeCluster> & wide_clusters,
    double & target_angle,
    double & best_gap_angle) const;
  bool findLargestGapCenter(
    const std::vector<ScanPoint> & points,
    const sensor_msgs::msg::LaserScan & scan,
    double & target_angle,
    double & gap_angle) const;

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

  static double normalizeAngle(double angle);
  static std::pair<double, double> toCartesian(const ScanPoint & point);
  static double effectiveBeamRange(float raw_range, double min_range, double max_range);

  void publishCmdVel(double linear_x, double angular_z);
  void publishStop();

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  rclcpp::Time last_scan_time_;
  bool scan_received_{false};
  bool timed_out_{false};
  bool odom_received_{false};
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

  double scan_timeout_sec_{0.50};
  double max_detect_range_{0.55};
  double finish_detect_range_{0.55};
  double recovery_search_range_{1.50};
  double fov_half_angle_{1.65};
  double max_fov_boost_{0.0};
  double safety_radius_{0.165};
  double cluster_distance_threshold_{0.12};
  double max_cone_diameter_{0.25};
  double min_gap_width_{0.29};
  double min_gap_angle_{0.35};
  double cone_continuity_weight_{0.50};
  double front_stop_dist_{0.25};
  double front_stop_half_angle_{0.52};
  double pivot_turn_speed_{0.80};
  double base_linear_speed_{0.12};
  double min_linear_scale_{0.20};
  double angular_kp_{2.2};
  double max_angular_speed_{1.20};
  int finish_empty_ticks_{3};
  double finish_cross_duration_sec_{0.15};
};

}  // namespace cone_drive

#endif  // CONE_DRIVE__CONE_DRIVER_HPP_
