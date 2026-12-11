#include "cone_drive/cone_node.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <memory>
#include <thread>

namespace cone_drive {

namespace {
constexpr double kPi = 3.14159265358979323846;
} // namespace

RunningConeNode::RunningConeNode(const rclcpp::NodeOptions &options)
    : Node("cone_drive", options), last_scan_time_(this->now()),
      has_received_scan_(false), timed_out_(false),
      stopping_(false), stop_sent_(false) {
  declare_and_load_parameters();

  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, rclcpp::SensorDataQoS(),
      std::bind(&RunningConeNode::on_scan, this, std::placeholders::_1));

  cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
      cmd_vel_topic_, 10);

  watchdog_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(watchdog_period_ms_),
      std::bind(&RunningConeNode::on_watchdog_timer, this));

  RCLCPP_INFO(this->get_logger(),
              "cone_drive started (range=%.2fm, front=[%.1f, %.1f]deg, "
              "timeout=%.2fs)",
              max_range_m_, front_max_rad_ * 180.0 / kPi,
              front_min_rad_ * 180.0 / kPi, scan_timeout_sec_);
}

void RunningConeNode::declare_and_load_parameters() {
  scan_topic_ = this->declare_parameter<std::string>("scan_topic", "/scan");
  cmd_vel_topic_ =
      this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
  max_range_m_ = this->declare_parameter<double>("max_range_m", 0.50);
  min_range_m_ = this->declare_parameter<double>("min_range_m", 0.12);

  const double front_min_deg =
      this->declare_parameter<double>("front_min_deg", -90.0);
  const double front_max_deg =
      this->declare_parameter<double>("front_max_deg", 90.0);
  front_min_rad_ = deg_to_rad(std::min(front_min_deg, front_max_deg));
  front_max_rad_ = deg_to_rad(std::max(front_min_deg, front_max_deg));

  scan_timeout_sec_ = this->declare_parameter<double>("scan_timeout_sec", 0.50);
  watchdog_period_ms_ = this->declare_parameter<int>("watchdog_period_ms", 50);

  linear_speed_ = this->declare_parameter<double>("linear_speed", 0.10);
  min_linear_speed_ = this->declare_parameter<double>("min_linear_speed", 0.04);
  slow_down_range_m_ =
      this->declare_parameter<double>("slow_down_range_m", 0.30);

  kp_angular_ = this->declare_parameter<double>("kp_angular", 2.5);
  max_angular_speed_ =
      this->declare_parameter<double>("max_angular_speed", 1.2);
  diff_deadband_m_ = this->declare_parameter<double>("diff_deadband_m", 0.02);
}

void RunningConeNode::on_scan(
    const sensor_msgs::msg::LaserScan::ConstSharedPtr &scan) {
  if (stopping_.load()) {
    return;
  }

  last_scan_time_ = this->now();
  has_received_scan_ = true;
  if (timed_out_) {
    timed_out_ = false;
    RCLCPP_INFO(this->get_logger(),
                "LiDAR scan resumed; resuming cone navigation.");
  }

  const SteeringResult result = compute_steering(*scan);
  if (!result.has_valid_beam) {
    publish_cmd_vel(0.0, 0.0);
    return;
  }

  publish_cmd_vel(result.linear_x, result.angular_z);

  RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
                       "L=%.3fm R=%.3fm diff=%.3fm -> v=%.2fm/s w=%.2frad/s",
                       result.left_min_m, result.right_min_m,
                       result.distance_diff_m, result.linear_x,
                       result.angular_z);
}

void RunningConeNode::on_watchdog_timer() {
  if (stopping_.load()) {
    return;
  }

  if (!has_received_scan_) {
    publish_cmd_vel(0.0, 0.0);
    return;
  }

  const double elapsed_sec = (this->now() - last_scan_time_).seconds();
  if (elapsed_sec > scan_timeout_sec_) {
    publish_cmd_vel(0.0, 0.0);
    if (!timed_out_) {
      timed_out_ = true;
      RCLCPP_WARN(this->get_logger(),
                  "Scan timeout (%.3fs > %.2fs): stopping TurtleBot3.",
                  elapsed_sec, scan_timeout_sec_);
    }
  }
}

SteeringResult RunningConeNode::compute_steering(
    const sensor_msgs::msg::LaserScan &scan) const {
  double left_min = max_range_m_;
  double right_min = max_range_m_;
  bool has_valid = false;

  const double effective_min =
      std::max(min_range_m_, static_cast<double>(scan.range_min));

  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double theta = normalize_angle(
        scan.angle_min + static_cast<double>(i) * scan.angle_increment);
    if (theta < front_min_rad_ || theta > front_max_rad_) {
      continue;
    }

    const float raw_range = scan.ranges[i];
    double clamped_dist = max_range_m_;

    if (std::isinf(raw_range) && raw_range > 0.0F) {
      clamped_dist = max_range_m_;
      has_valid = true;
    } else if (std::isfinite(raw_range) && raw_range >= effective_min) {
      clamped_dist = std::min(static_cast<double>(raw_range), max_range_m_);
      has_valid = true;
    } else {
      continue;
    }

    if (theta >= 0.0) {
      left_min = std::min(left_min, clamped_dist);
    } else {
      right_min = std::min(right_min, clamped_dist);
    }
  }

  // Positive diff (left > right) rotates CCW (+z) toward left; negative rotates
  // CW (-z) toward right.
  const double diff = left_min - right_min;
  double angular_z = 0.0;
  if (std::abs(diff) > diff_deadband_m_) {
    angular_z =
        std::clamp(kp_angular_ * diff, -max_angular_speed_, max_angular_speed_);
  }

  const double closest_front = std::min(left_min, right_min);
  double linear_x = linear_speed_;
  if (closest_front < slow_down_range_m_ &&
      slow_down_range_m_ > effective_min) {
    const double ratio = std::clamp((closest_front - effective_min) /
                                        (slow_down_range_m_ - effective_min),
                                    0.0, 1.0);
    linear_x = min_linear_speed_ + ratio * (linear_speed_ - min_linear_speed_);
  }

  return SteeringResult{left_min, right_min, diff,
                        linear_x, angular_z, has_valid};
}

void RunningConeNode::stop_robot() {
  stopping_.store(true);
  if (stop_sent_.exchange(true) || !rclcpp::ok()) {
    return;
  }

  RCLCPP_INFO(this->get_logger(), "Stopping TurtleBot3 before shutdown.");
  for (int i = 0; i < 5; ++i) {
    publish_cmd_vel(0.0, 0.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
}

void RunningConeNode::publish_cmd_vel(double linear_x, double angular_z) {
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = this->now();
  cmd.header.frame_id = "base_link";
  cmd.twist.linear.x = linear_x;
  cmd.twist.angular.z = angular_z;
  cmd_pub_->publish(cmd);
}

double RunningConeNode::normalize_angle(double rad) {
  return std::atan2(std::sin(rad), std::cos(rad));
}

double RunningConeNode::deg_to_rad(double deg) { return deg * kPi / 180.0; }

} // namespace cone_drive

namespace {
std::atomic<bool> g_stop_requested{false};

void handle_stop_signal(int /*sig*/) {
  g_stop_requested.store(true);
}

void install_stop_signal_handlers() {
  struct sigaction sa {};
  sa.sa_handler = handle_stop_signal;
  sigemptyset(&sa.sa_mask);
  sa.sa_flags = 0;
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);
  sigaction(SIGHUP, &sa, nullptr);
  sigaction(SIGQUIT, &sa, nullptr);
}
}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv, rclcpp::InitOptions(),
               rclcpp::SignalHandlerOptions::None);
  install_stop_signal_handlers();

  auto node = std::make_shared<cone_drive::RunningConeNode>();
  auto context = node->get_node_base_interface()->get_context();
  context->add_pre_shutdown_callback([node]() { node->stop_robot(); });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  while (rclcpp::ok() && !g_stop_requested.load()) {
    executor.spin_once(std::chrono::milliseconds(20));
  }

  node->stop_robot();
  rclcpp::shutdown();
  return 0;
}
