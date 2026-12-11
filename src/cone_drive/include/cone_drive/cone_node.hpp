#ifndef CONE_DRIVE__CONE_NODE_HPP_
#define CONE_DRIVE__CONE_NODE_HPP_

#include <atomic>
#include <string>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace cone_drive
{

/// Holds the front-hemisphere distance summary and resulting steering command.
struct SteeringResult
{
  double left_min_m;
  double right_min_m;
  double distance_diff_m;
  double linear_x;
  double angular_z;
  bool has_valid_beam;
};

/**
 * @brief TurtleBot3 S-cone navigation node.
 *
 * Inspects front LiDAR beams from +90 deg (left) to -90 deg (right) within
 * max_range_m (0.50 m), compares left/right distances to steer toward the
 * farther/open side, and stops the robot if no scan arrives for > 0.5 s.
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

  SteeringResult compute_steering(const sensor_msgs::msg::LaserScan & scan) const;
  void publish_cmd_vel(double linear_x, double angular_z);

  static double normalize_angle(double rad);
  static double deg_to_rad(double deg);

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

  // Watchdog state
  rclcpp::Time last_scan_time_;
  bool has_received_scan_;
  bool timed_out_;
  std::atomic<bool> stopping_;
  std::atomic<bool> stop_sent_;
};

}  // namespace cone_drive

#endif  // CONE_DRIVE__CONE_NODE_HPP_
