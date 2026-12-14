#ifndef CONE_DRIVE__CONE_NODE_HPP_
#define CONE_DRIVE__CONE_NODE_HPP_

#include <atomic>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace cone_drive
{

/// 2D point in the robot frame (x forward, y left) in meters.
struct Point
{
  double x;
  double y;
};

/// Estimated position of the closest cone within 45 cm.
struct ConeEstimate
{
  double x;
  double y;
  double distance_m;
  double angle_rad;
};

/// Holds the steering computation result for logging and publishing.
struct SteeringResult
{
  double left_min_m;
  double right_min_m;
  double front_center_min_m;
  double distance_diff_m;
  std::optional<ConeEstimate> cone;
  double linear_x;
  double angular_z;
  bool has_valid_beam;
};

/**
 * @brief TurtleBot3 Burger S-cone navigation node.
 *
 * Uses front LiDAR beams (+90 deg to -90 deg) within 50 cm (0.50 m):
 * 1. Compares left/right distances and turns toward the farther side.
 * 2. When a cone distance is <= 45 cm (0.45 m), estimates the cone's (x, y)
 *    position and rotates away from the estimated cone angle.
 * 3. Stops the robot if no scan arrives for > 0.5 s or on shutdown signals.
 */
class RunningConeNode : public rclcpp::Node
{
public:
  explicit RunningConeNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  void stop_robot();

private:
  void declare_and_load_parameters();
  void on_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan);
  void on_watchdog_timer();

  SteeringResult compute_steering(const sensor_msgs::msg::LaserScan & scan);
  std::vector<ConeEstimate> estimate_cones(
    const std::vector<Point> & points) const;
  void publish_cmd_vel(double linear_x, double angular_z);

  static double normalize_angle(double rad);
  static double deg_to_rad(double deg);
  static double rad_to_deg(double rad);

  // ROS interfaces
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  // Parameters
  std::string scan_topic_;
  std::string cmd_vel_topic_;
  double max_range_m_;
  double min_range_m_;
  double front_min_rad_;
  double front_max_rad_;
  double scan_timeout_sec_;
  int watchdog_period_ms_;
  double linear_speed_;
  double min_linear_speed_;
  double slow_down_range_m_;
  double kp_angular_;
  double max_angular_speed_;
  double diff_deadband_m_;
  double cone_detect_range_m_;
  double cone_cluster_gap_m_;
  double cone_avoid_max_rad_;
  double kp_cone_avoid_;
  double steering_alpha_;
  double finish_clear_timeout_sec_;
  int min_cone_scans_to_arm_;

  // State
  double filtered_angular_z_;
  double last_turn_sign_;
  double dead_ahead_avoid_sign_;
  double last_cone_dist_;
  int cone_scan_count_;
  int finish_barrier_count_;
  bool has_entered_course_;
  bool course_finished_;
  rclcpp::Time last_obstacle_time_;
  rclcpp::Time last_scan_time_;
  bool has_received_scan_;
  bool timed_out_;
  std::atomic<bool> stopping_;
  std::atomic<bool> stop_sent_;
};

}  // namespace cone_drive

#endif  // CONE_DRIVE__CONE_NODE_HPP_
