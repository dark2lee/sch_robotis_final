#include "cone_drive/cone_node.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <memory>
#include <thread>
#include <vector>

namespace cone_drive {

namespace {
constexpr double kPi = 3.14159265358979323846;
} // namespace

RunningConeNode::RunningConeNode(const rclcpp::NodeOptions &options)
    : Node("cone_drive", options), filtered_angular_z_(0.0),
      last_turn_sign_(1.0), dead_ahead_avoid_sign_(0.0), last_cone_dist_(0.0),
      cone_scan_count_(0), finish_barrier_count_(0), has_entered_course_(false), course_finished_(false),
      last_obstacle_time_(this->now()), last_scan_time_(this->now()),
      has_received_scan_(false), timed_out_(false), stopping_(false),
      stop_sent_(false) {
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
              "cone_detect=%.2fm, timeout=%.2fs)",
              max_range_m_, rad_to_deg(front_max_rad_),
              rad_to_deg(front_min_rad_), cone_detect_range_m_,
              scan_timeout_sec_);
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
  min_linear_speed_ = this->declare_parameter<double>("min_linear_speed", 0.06);
  slow_down_range_m_ =
      this->declare_parameter<double>("slow_down_range_m", 0.34);

  kp_angular_ = this->declare_parameter<double>("kp_angular", 1.8);
  max_angular_speed_ =
      this->declare_parameter<double>("max_angular_speed", 0.72);
  diff_deadband_m_ = this->declare_parameter<double>("diff_deadband_m", 0.01);

  cone_detect_range_m_ =
      this->declare_parameter<double>("cone_detect_range_m", 0.45);
  cone_cluster_gap_m_ =
      this->declare_parameter<double>("cone_cluster_gap_m", 0.08);
  const double cone_avoid_max_deg =
      this->declare_parameter<double>("cone_avoid_max_deg", 65.0);
  cone_avoid_max_rad_ = deg_to_rad(std::clamp(cone_avoid_max_deg, 10.0, 90.0));
  kp_cone_avoid_ = this->declare_parameter<double>("kp_cone_avoid", 0.95);
  steering_alpha_ = std::clamp(
      this->declare_parameter<double>("steering_alpha", 0.55), 0.05, 1.0);
  finish_clear_timeout_sec_ =
      this->declare_parameter<double>("finish_clear_timeout_sec", 2.5);
  min_cone_scans_to_arm_ =
      std::max(1, static_cast<int>(this->declare_parameter<int>(
                      "min_cone_scans_to_arm", 15)));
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

  if (course_finished_) {
    publish_cmd_vel(0.0, 0.0);
    return;
  }

  const SteeringResult result = compute_steering(*scan);
  if (!result.has_valid_beam) {
    filtered_angular_z_ = 0.0;
    publish_cmd_vel(0.0, 0.0);
    RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "No valid front LiDAR beam (>= %.2fm in [%.1f, %.1f]deg): stopping.",
        min_range_m_, rad_to_deg(front_min_rad_), rad_to_deg(front_max_rad_));
    return;
  }

  const double clear_limit_m = std::max(min_range_m_, max_range_m_ - 0.01);
  const bool obstacle_in_range = result.cone.has_value() ||
                                 (result.left_min_m < clear_limit_m) ||
                                 (result.right_min_m < clear_limit_m);
  if (result.cone) {
    ++cone_scan_count_;
    if (cone_scan_count_ >= min_cone_scans_to_arm_) {
      has_entered_course_ = true;
    }
  }
  const double min_lr = std::min(result.left_min_m, result.right_min_m);
  const double max_lr = std::max(result.left_min_m, result.right_min_m);
  const bool barrier_now =
      has_entered_course_ && (result.front_center_min_m < 0.25) &&
      ((result.left_min_m < 0.26 && result.right_min_m < 0.26) ||
       (min_lr < 0.22 && max_lr < 0.30));
  if (barrier_now) {
    ++finish_barrier_count_;
  } else {
    finish_barrier_count_ = 0;
  }
  if (finish_barrier_count_ >= 3) {
    course_finished_ = true;
    filtered_angular_z_ = 0.0;
    publish_cmd_vel(0.0, 0.0);
    RCLCPP_INFO(
        this->get_logger(),
        "Course finished (finish barrier detected: L=%.2fm R=%.2fm): stopping.",
        result.left_min_m, result.right_min_m);
    return;
  }

  if (obstacle_in_range) {
    last_obstacle_time_ = last_scan_time_;
  } else if (has_entered_course_ && finish_clear_timeout_sec_ > 0.0) {
    const double clear_sec = (last_scan_time_ - last_obstacle_time_).seconds();
    if (clear_sec >= finish_clear_timeout_sec_) {
      course_finished_ = true;
      filtered_angular_z_ = 0.0;
      publish_cmd_vel(0.0, 0.0);
      RCLCPP_INFO(
          this->get_logger(),
          "Course finished (clear of cones within %.2fm for %.2fs): stopping.",
          clear_limit_m, clear_sec);
      return;
    }
    if (clear_sec >= 1.5) {
      RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 800,
          "Course clear (no cones < %.2fm: %.2fs / %.2fs)...",
          clear_limit_m, clear_sec, finish_clear_timeout_sec_);
    }
  }

  publish_cmd_vel(result.linear_x, result.angular_z);

  if (result.cone) {
    RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 500,
        "L=%.3fm R=%.3fm diff=%.3fm | cone(d=%.3fm, ang=%.1fdeg) -> "
        "v=%.2fm/s w=%.2frad/s",
        result.left_min_m, result.right_min_m, result.distance_diff_m,
        result.cone->distance_m, rad_to_deg(result.cone->angle_rad),
        result.linear_x, result.angular_z);
  } else {
    RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 500,
        "L=%.3fm R=%.3fm diff=%.3fm | no cone <=%.2fm -> v=%.2fm/s w=%.2frad/s",
        result.left_min_m, result.right_min_m, result.distance_diff_m,
        cone_detect_range_m_, result.linear_x, result.angular_z);
  }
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
    filtered_angular_z_ = 0.0;
    dead_ahead_avoid_sign_ = 0.0;
    last_cone_dist_ = 0.0;
    publish_cmd_vel(0.0, 0.0);
    if (!timed_out_) {
      timed_out_ = true;
      RCLCPP_WARN(this->get_logger(),
                  "Scan timeout (%.3fs > %.2fs): stopping TurtleBot3.",
                  elapsed_sec, scan_timeout_sec_);
    }
  }
}

SteeringResult
RunningConeNode::compute_steering(const sensor_msgs::msg::LaserScan &scan) {
  double left_min = max_range_m_;
  double right_min = max_range_m_;
  double side_left_min = max_range_m_;
  double side_right_min = max_range_m_;
  double front_center_min = max_range_m_;
  bool has_valid = false;
  std::vector<Point> near_points;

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
      const double r = static_cast<double>(raw_range);
      clamped_dist = std::min(r, max_range_m_);
      has_valid = true;
      // Estimate upcoming cones inside +-cone_avoid_max_rad_ (ignore cones
      // already past +-65 deg beside the robot so it won't over-turn).
      if (r <= cone_detect_range_m_ && std::abs(theta) <= cone_avoid_max_rad_) {
        near_points.push_back(Point{r * std::cos(theta), r * std::sin(theta)});
      }
    } else {
      continue;
    }

    if (std::abs(theta) <= deg_to_rad(25.0)) {
      front_center_min = std::min(front_center_min, clamped_dist);
    }

    // Attenuate side rays near +-90 deg with cos(theta) so passed cones
    // beside the wheels do not cause over-rotation on gentle curves.
    const double angle_weight = std::max(0.0, std::cos(theta));
    const double weighted_dist =
        max_range_m_ - angle_weight * (max_range_m_ - clamped_dist);

    if (theta >= 0.0) {
      left_min = std::min(left_min, weighted_dist);
      if (theta >= deg_to_rad(15.0)) {
        side_left_min = std::min(side_left_min, weighted_dist);
      }
    } else {
      right_min = std::min(right_min, weighted_dist);
      if (theta <= -deg_to_rad(15.0)) {
        side_right_min = std::min(side_right_min, weighted_dist);
      }
    }
  }

  if (!has_valid) {
    return SteeringResult{max_range_m_, max_range_m_, max_range_m_, 0.0,
                          std::nullopt, 0.0,          0.0,          false};
  }

  // 1. Initial algorithm: compare left vs right distance within 50 cm and
  // steer toward the farther side.
  const double diff = left_min - right_min;
  double angular_z = 0.0;
  if (std::abs(diff) > diff_deadband_m_) {
    angular_z = kp_angular_ * diff;
  }

  // 2. If any cone distance is <= 45 cm, estimate all cone clusters and
  // balance lateral repulsion across left and right sides so gentle gates stay
  // centered while sharp one-sided bends still turn tightly.
  std::sort(near_points.begin(), near_points.end(),
            [](const Point &a, const Point &b) {
              return std::atan2(a.y, a.x) < std::atan2(b.y, b.x);
            });
  const std::vector<ConeEstimate> cones = estimate_cones(near_points);
  std::optional<ConeEstimate> cone;
  if (!cones.empty()) {
    cone = *std::min_element(cones.begin(), cones.end(),
                             [](const ConeEstimate &a, const ConeEstimate &b) {
                               return a.distance_m < b.distance_m;
                             });
  }

  double closest_dist = std::min(left_min, right_min);
  double front_proximity = 0.0;
  double front_align = 0.0;
  if (cone) {
    closest_dist = std::min(closest_dist, cone->distance_m);

    if (dead_ahead_avoid_sign_ != 0.0 &&
        cone->distance_m > last_cone_dist_ + 0.08) {
      dead_ahead_avoid_sign_ = 0.0;
    }
    last_cone_dist_ = cone->distance_m;

    double closest_avoid_sign = last_turn_sign_;
    if (dead_ahead_avoid_sign_ != 0.0 &&
        std::abs(cone->angle_rad) < deg_to_rad(12.0)) {
      closest_avoid_sign = dead_ahead_avoid_sign_;
    } else {
      dead_ahead_avoid_sign_ = 0.0;
      if (std::abs(cone->angle_rad) > deg_to_rad(3.0)) {
        closest_avoid_sign = (cone->angle_rad > 0.0) ? -1.0 : 1.0;
      } else {
        const double side_diff = side_left_min - side_right_min;
        const double side_min = std::min(side_left_min, side_right_min);
        if (std::abs(side_diff) > 0.05 && side_min < max_range_m_ - 0.05) {
          closest_avoid_sign = (side_diff > 0.0) ? 1.0 : -1.0;
        } else {
          closest_avoid_sign = last_turn_sign_;
        }
        // Latch direction for dead-ahead cones so tiny ray asymmetry near
        // 0 deg does not flip turn direction against the corridor curve.
        dead_ahead_avoid_sign_ = closest_avoid_sign;
      }
    }

    const double denom = std::max(0.05, cone_detect_range_m_ - effective_min);
    double best_right_turn_w = 0.0; // negative angular_z (from left cones)
    double best_left_turn_w = 0.0;  // positive angular_z (from right cones)

    for (const ConeEstimate &c : cones) {
      double c_sign = closest_avoid_sign;
      if (!(dead_ahead_avoid_sign_ != 0.0 &&
            std::abs(c.angle_rad) < deg_to_rad(12.0))) {
        if (std::abs(c.angle_rad) > deg_to_rad(3.0)) {
          c_sign = (c.angle_rad > 0.0) ? -1.0 : 1.0;
        }
      }

      double dist_risk =
          std::clamp((cone_detect_range_m_ - c.distance_m) / denom, 0.0, 1.0);
      if (std::abs(c.angle_rad) < deg_to_rad(15.0)) {
        // Gentle early avoidance for cones right ahead (+-15 deg) so the
        // robot clears latched dead-ahead cones cleanly without spinning wildly.
        const double center_ratio =
            1.0 - std::abs(c.angle_rad) / deg_to_rad(15.0);
        const double base_risk =
            (dead_ahead_avoid_sign_ != 0.0) ? 0.18 : 0.14;
        dist_risk = std::max(dist_risk, base_risk + 0.14 * center_ratio);
      }

      // Taper steering with cos(angle)^1.5 and damp further when an opposite
      // cone (< 0.46 m) is present so the robot does not rotate past a gate.
      double ang_weight =
          std::pow(std::max(0.0, std::cos(c.angle_rad)), 1.5);
      const double opp_min = (c_sign < 0.0) ? right_min : left_min;
      const double opp_limit_m = std::max(0.32, max_range_m_ - 0.04);
      if (std::abs(c.angle_rad) > deg_to_rad(22.0) && opp_min < opp_limit_m) {
        const double opp_scale =
            std::clamp((opp_min - 0.28) / (opp_limit_m - 0.28), 0.15, 1.0);
        ang_weight *= opp_scale * opp_scale;
      }

      const double push_w = c_sign * kp_cone_avoid_ * dist_risk * ang_weight;
      if (push_w < 0.0) {
        best_right_turn_w = std::min(best_right_turn_w, push_w);
      } else {
        best_left_turn_w = std::max(best_left_turn_w, push_w);
      }
    }

    if (std::abs(cone->angle_rad) < deg_to_rad(15.0)) {
      front_proximity =
          std::max(std::clamp((cone_detect_range_m_ - cone->distance_m) / denom,
                              0.0, 1.0),
                   0.30);
      front_align = std::clamp(
          1.0 - std::abs(cone->angle_rad) / deg_to_rad(15.0), 0.0, 1.0);
    }

    angular_z += (best_right_turn_w + best_left_turn_w);
  } else {
    dead_ahead_avoid_sign_ = 0.0;
    last_cone_dist_ = 0.0;
  }

  const double raw_angular_z =
      std::clamp(angular_z, -max_angular_speed_, max_angular_speed_);
  if (std::abs(raw_angular_z) > 0.10) {
    last_turn_sign_ = (raw_angular_z > 0.0) ? 1.0 : -1.0;
  }

  // React quickly only when a front cone (< 35 deg) requires reversing turn
  // direction; avoid snappy ping-ponging between side cones at +-60 deg.
  const bool front_cone_flip = cone &&
                               std::abs(cone->angle_rad) < deg_to_rad(35.0) &&
                               (raw_angular_z * filtered_angular_z_ < -0.002);
  const double alpha =
      front_cone_flip ? std::max(steering_alpha_, 0.80) : steering_alpha_;
  filtered_angular_z_ =
      alpha * raw_angular_z + (1.0 - alpha) * filtered_angular_z_;
  angular_z =
      std::clamp(filtered_angular_z_, -max_angular_speed_, max_angular_speed_);

  double linear_x = linear_speed_;
  if (front_align > 0.0) {
    linear_x = std::min(
        linear_x,
        std::max(min_linear_speed_,
                 linear_speed_ * (1.0 - 0.40 * front_align * front_proximity)));
  }
  if (closest_dist < slow_down_range_m_ && slow_down_range_m_ > effective_min) {
    const double ratio = std::clamp((closest_dist - effective_min) /
                                        (slow_down_range_m_ - effective_min),
                                    0.0, 1.0);
    linear_x =
        std::min(linear_x, min_linear_speed_ +
                               ratio * (linear_speed_ - min_linear_speed_));
  }

  // Slow forward speed on sharp turns to tighten turning radius inside bends.
  const double turn_denom = std::max(0.1, max_angular_speed_ - 0.15);
  const double turn_ratio =
      std::clamp((std::abs(angular_z) - 0.15) / turn_denom, 0.0, 1.0);
  const double turn_speed_limit =
      linear_speed_ - turn_ratio * (linear_speed_ - min_linear_speed_);
  linear_x = std::min(linear_x, turn_speed_limit);

  return SteeringResult{left_min, right_min, front_center_min, diff,
                        cone,     linear_x,  angular_z,        true};
}

std::vector<ConeEstimate>
RunningConeNode::estimate_cones(const std::vector<Point> &points) const {
  std::vector<ConeEstimate> cones;
  if (points.empty()) {
    return cones;
  }

  // Group angle-sorted points <= 45 cm into contiguous clusters and return
  // the centroid of every cluster as an estimated cone position.
  std::size_t start = 0;

  while (start < points.size()) {
    std::size_t end = start;
    double sum_x = points[start].x;
    double sum_y = points[start].y;
    while (end + 1 < points.size()) {
      const double step = std::hypot(points[end + 1].x - points[end].x,
                                     points[end + 1].y - points[end].y);
      if (step > cone_cluster_gap_m_) {
        break;
      }
      ++end;
      sum_x += points[end].x;
      sum_y += points[end].y;
    }

    const double count = static_cast<double>(end - start + 1);
    const double cx = sum_x / count;
    const double cy = sum_y / count;
    const double dist = std::hypot(cx, cy);
    cones.push_back(ConeEstimate{cx, cy, dist, std::atan2(cy, cx)});

    start = end + 1;
  }

  return cones;
}

void RunningConeNode::stop_robot() {
  stopping_.store(true);
  filtered_angular_z_ = 0.0;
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

double RunningConeNode::rad_to_deg(double rad) { return rad * 180.0 / kPi; }

} // namespace cone_drive

namespace {
std::atomic<bool> g_stop_requested{false};

void handle_stop_signal(int /*sig*/) { g_stop_requested.store(true); }

void install_stop_signal_handlers() {
  struct sigaction sa{};
  sa.sa_handler = handle_stop_signal;
  sigemptyset(&sa.sa_mask);
  sa.sa_flags = 0;
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);
  sigaction(SIGHUP, &sa, nullptr);
  sigaction(SIGQUIT, &sa, nullptr);
}
} // namespace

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
