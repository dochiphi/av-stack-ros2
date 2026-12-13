#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

using namespace std::chrono_literals;

class AvoidNode : public rclcpp::Node
{
public:
  AvoidNode() : Node("avoid_node")
  {
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/model/vehicle_blue/cmd_vel", 10);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/model/vehicle_blue/odometry", 10,
      [this](nav_msgs::msg::Odometry::SharedPtr msg) {
        x_ = msg->pose.pose.position.x;
        y_ = msg->pose.pose.position.y;
        const auto & q = msg->pose.pose.orientation;
        yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        have_odom_ = true;
      });

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/model/vehicle_blue/scan", 10,
      [this](sensor_msgs::msg::LaserScan::SharedPtr msg) {
        update_zones(*msg);
        nearest_ = std::min(front_, std::min(left_, right_));
        min_clearance_ = std::min(min_clearance_, nearest_);
        if (nearest_ < emergency_dist_ && !hit_logged_) { log_nearest_hit(*msg); hit_logged_ = true; }
        last_scan_time_ = now();
        have_scan_ = true;
      });

    timer_ = create_wall_timer(50ms, [this]() { control_loop(); });
    RCLCPP_INFO(get_logger(), "avoid_node started: goal (%.1f, %.1f)", goal_x_, goal_y_);
  }

private:
  // front = distance ahead in our own path (corridor as wide as the vehicle + margin)
  // left/right = gap from any other hit to the vehicle outline
  void update_zones(const sensor_msgs::msg::LaserScan & s)
  {
    const double inf = std::numeric_limits<double>::infinity();
    front_ = inf; left_ = inf; right_ = inf;
    left_front_ = left_rear_ = right_front_ = right_rear_ = inf;
    for (size_t i = 0; i < s.ranges.size(); ++i) {
      double r = s.ranges[i];
      if (!std::isfinite(r) || r < s.range_min) continue;
      double ang = s.angle_min + i * s.angle_increment;
      double px = kLidarX + r * std::cos(ang), py = r * std::sin(ang);
      bool in_path = std::fabs(py) < kBodyHalfW + kPathMargin;
      if (in_path && px > kBodyXMax) {
        front_ = std::min(front_, px - kBodyXMax);
      } else {
        double dx = std::max({kBodyXMin - px, 0.0, px - kBodyXMax});
        double dy = std::max(std::fabs(py) - kBodyHalfW, 0.0);
        double gap = std::hypot(dx, dy);
        if (py >= 0.0) {
          left_ = std::min(left_, gap);
          if (px >= 0.0) left_front_ = std::min(left_front_, gap); else left_rear_ = std::min(left_rear_, gap);
        } else {
          right_ = std::min(right_, gap);
          if (px >= 0.0) right_front_ = std::min(right_front_, gap); else right_rear_ = std::min(right_rear_, gap);
        }
      }
    }
  }

  void log_nearest_hit(const sensor_msgs::msg::LaserScan & s)
  {
    double best = std::numeric_limits<double>::infinity();
    double best_ang = 0.0, best_r = 0.0, best_px = 0.0, best_py = 0.0;
    for (size_t i = 0; i < s.ranges.size(); ++i) {
      double r = s.ranges[i];
      if (!std::isfinite(r) || r < s.range_min) continue;
      double ang = s.angle_min + i * s.angle_increment;
      double px = kLidarX + r * std::cos(ang), py = r * std::sin(ang);
      double dx = std::max({kBodyXMin - px, 0.0, px - kBodyXMax});
      double dy = std::max(std::fabs(py) - kBodyHalfW, 0.0);
      double gap = std::hypot(dx, dy);
      if (gap < best) { best = gap; best_ang = ang; best_r = r; best_px = px; best_py = py; }
    }
    RCLCPP_WARN(get_logger(), "nearest hit: angle %.1f deg, range %.2f m, point in vehicle frame (%.2f, %.2f), gap %.2f m, yaw %.1f deg",
                best_ang * 180.0 / M_PI, best_r, best_px, best_py, best, yaw_ * 180.0 / M_PI);
  }

  static double angle_diff(double a, double b)
  {
    double d = a - b;
    while (d > M_PI) d -= 2.0 * M_PI;
    while (d < -M_PI) d += 2.0 * M_PI;
    return d;
  }

  void log_mode(const char * mode)
  {
    if (mode != last_mode_) {
      RCLCPP_INFO(get_logger(), "%s (x=%.2f y=%.2f front=%.2f left=%.2f right=%.2f)",
                  mode, x_, y_, front_, left_, right_);
      last_mode_ = mode;
    }
  }

  void control_loop()
  {
    geometry_msgs::msg::Twist cmd;  // zeros = stop
    bool scan_fresh = have_scan_ && (now() - last_scan_time_).seconds() < 0.5;

    if (done_ || !have_odom_ || !scan_fresh) {
      if (!done_ && have_odom_) log_mode("waiting for data, stopped");
      cmd_pub_->publish(cmd);
      return;
    }

    double dx = goal_x_ - x_, dy = goal_y_ - y_;
    double dist = std::hypot(dx, dy);
    if (dist < goal_tol_) {
      done_ = true;
      RCLCPP_INFO(get_logger(), "goal reached: final error %.3f m, closest gap to body %.2f m",
                  dist, min_clearance_);
      cmd_pub_->publish(cmd);
      return;
    }

    double heading_err = angle_diff(std::atan2(dy, dx), yaw_);
    double w = 1.0 * heading_err;
    double v = std::clamp(0.5 * dist, 0.1, 0.5);

    if (nearest_ < emergency_dist_) {
      log_mode("gap under 0.1 m, emergency stop");
      cmd_pub_->publish(cmd);
      return;
    }

    if (front_ < avoid_dist_) {
      // obstacle ahead: turn toward the clearer side, slow down, stop if very close
      double dir = (left_ > right_) ? 1.0 : -1.0;
      w = dir * 0.6;
      if (dir < 0.0 && heading_err > 1.4) w = 0.0;   // don't turn more than about 80 deg away from the goal
      if (dir > 0.0 && heading_err < -1.4) w = 0.0;
      if (left_rear_ < repel_dist_ && w < 0.0) w = 0.0;
      if (right_rear_ < repel_dist_ && w > 0.0) w = 0.0;
      v = std::clamp(0.4 * (front_ - stop_dist_), 0.0, 0.3);
      log_mode(dir > 0 ? "avoiding: turning left" : "avoiding: turning right");
    } else {
      // don't steer back toward the goal into something beside us
      if (w > 0.0 && left_ < side_dist_) w = 0.0;
      if (w < 0.0 && right_ < side_dist_) w = 0.0;
      // nose close on one side: turn away (the nose swings away from it)
      if (left_front_ < repel_dist_) w = -0.4;
      if (right_front_ < repel_dist_) w = 0.4;
      // tail close on one side: turning the other way swings the tail into it, so don't
      if (left_rear_ < repel_dist_ && w < 0.0) w = 0.0;
      if (right_rear_ < repel_dist_ && w > 0.0) w = 0.0;
      log_mode(w == 0.0 && std::fabs(heading_err) > 0.05 ? "passing obstacle" : "heading to goal");
    }

    cmd.linear.x = v;
    cmd.angular.z = std::clamp(w, -0.8, 0.8);
    cmd_pub_->publish(cmd);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  double x_ = 0.0, y_ = 0.0, yaw_ = 0.0;
  double front_ = std::numeric_limits<double>::infinity();
  double left_ = std::numeric_limits<double>::infinity();
  double right_ = std::numeric_limits<double>::infinity();
  double min_clearance_ = std::numeric_limits<double>::infinity();
  rclcpp::Time last_scan_time_;
  bool have_odom_ = false, have_scan_ = false, done_ = false;
  const char * last_mode_ = "";

  const double goal_x_ = 7.0, goal_y_ = 0.0;  // odom frame: 7 m ahead of start, past the box
  const double goal_tol_ = 0.2;   // m
  // all distances below are gaps to the vehicle outline, not to the lidar
  const double avoid_dist_ = 1.2;     // m, front gap that triggers avoidance
  const double stop_dist_ = 0.4;      // m, front gap where forward speed reaches 0
  const double side_dist_ = 0.6;      // m, don't turn toward a side closer than this
  const double repel_dist_ = 0.3;     // m, steer away from a side closer than this
  const double emergency_dist_ = 0.1; // m, stop if anything is closer than this
  double nearest_ = std::numeric_limits<double>::infinity();
  bool hit_logged_ = false;
  double left_front_ = 0.0, left_rear_ = 0.0, right_front_ = 0.0, right_rear_ = 0.0;

  // vehicle outline in the vehicle frame (from the world SDF)
  static constexpr double kLidarX = 0.649;     // lidar ahead of vehicle origin
  static constexpr double kBodyXMin = -1.157;  // rear of chassis
  static constexpr double kBodyXMax = 0.855;   // front of chassis and wheels
  static constexpr double kBodyHalfW = 0.925;  // wheel offset 0.625 + sphere radius 0.3
  static constexpr double kPathMargin = 0.2;   // extra corridor width on each side
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AvoidNode>());
  rclcpp::shutdown();
  return 0;
}
