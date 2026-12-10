#ifndef CONE_DRIVE__CONE_DRIVER_HPP_
#define CONE_DRIVE__CONE_DRIVER_HPP_

#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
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
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void watchdogCallback();

  std::vector<ScanPoint> extractForwardPoints(
    const sensor_msgs::msg::LaserScan & scan) const;
  std::vector<ConeCluster> extractConeClusters(
    const std::vector<ScanPoint> & points) const;
  bool findConePairMidpoint(
    const std::vector<ConeCluster> & clusters,
    const std::vector<ScanPoint> & points,
    double & target_angle) const;
  std::vector<ScanPoint> addVirtualBoundaryPoints(
    const std::vector<ScanPoint> & points) const;
  bool findLargestGapCenter(
    const std::vector<ScanPoint> & points,
    double & target_angle) const;
  double applySafetyBubbleAvoidance(
    const std::vector<ScanPoint> & points,
    double target_angle) const;
  bool isFrontBlocked(const std::vector<ScanPoint> & points) const;
  double chooseWiderSideTurnDirection(
    const sensor_msgs::msg::LaserScan & scan) const;
  static double normalizeAngle(double angle);

  void publishCmdVel(double linear_x, double angular_z);
  void publishStop();

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  rclcpp::Time last_scan_time_;
  bool scan_received_{false};
  bool timed_out_{false};

  // Finish-line detection state
  bool has_seen_cones_{false};
  bool crossing_finish_{false};
  bool finished_{false};
  int empty_cone_ticks_{0};
  rclcpp::Time finish_cross_start_time_;

  // ROS 2 configurable driving parameters
  double scan_timeout_sec_{0.50};
  double max_detect_range_{0.50};
  double finish_detect_range_{0.50};
  double fov_half_angle_{1.75};
  double safety_radius_{0.155};
  double cluster_distance_threshold_{0.12};
  double max_cone_diameter_{0.25};
  double min_gap_width_{0.24};
  double min_gap_angle_{0.35};
  double front_stop_dist_{0.24};
  double front_stop_half_angle_{0.52};
  double pivot_turn_speed_{0.80};
  double base_linear_speed_{0.13};
  double min_linear_scale_{0.40};
  double angular_kp_{2.2};
  double max_angular_speed_{1.20};
  int finish_empty_ticks_{20};
  double finish_cross_duration_sec_{0.40};
};

}  // namespace cone_drive

#endif  // CONE_DRIVE__CONE_DRIVER_HPP_
