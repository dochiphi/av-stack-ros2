#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

using namespace std::chrono_literals;

class ObstacleStopNode : public rclcpp::Node
{
public:
  ObstacleStopNode() : Node("obstacle_stop_node")
  {
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(
      "/model/vehicle_blue/cmd_vel", 10);

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/model/vehicle_blue/scan", 10,
      [this](sensor_msgs::msg::LaserScan::SharedPtr msg) {
        front_min_ = closest_in_front(*msg);
        last_scan_time_ = now();
        have_scan_ = true;
      });

    timer_ = create_wall_timer(50ms, [this]() { control_loop(); });
    RCLCPP_INFO(get_logger(), "obstacle_stop_node started: stop distance %.2f m", stop_distance_);
  }

private:
  double closest_in_front(const sensor_msgs::msg::LaserScan & scan)
  {
    double closest = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      double angle = scan.angle_min + i * scan.angle_increment;
      if (std::fabs(angle) > half_cone_) continue;          // outside front cone
      double r = scan.ranges[i];
      if (!std::isfinite(r) || r < scan.range_min) continue; // no hit or invalid
      if (r < closest) closest = r;
    }
    return closest;
  }

  void control_loop()
  {
    geometry_msgs::msg::Twist cmd;  // zeros = stop

    bool scan_fresh = have_scan_ && (now() - last_scan_time_).seconds() < 0.5;
    bool clear = scan_fresh && front_min_ > stop_distance_;

    if (clear) cmd.linear.x = std::clamp(0.5 * (front_min_ - stop_distance_), 0.05, 0.5);

    if (clear != was_clear_) {
      if (clear) {
        RCLCPP_INFO(get_logger(), "path clear, driving");
      } else if (!scan_fresh) {
        RCLCPP_WARN(get_logger(), "no recent scan, stopping");
      } else {
        RCLCPP_WARN(get_logger(), "obstacle at %.2f m, stopping", front_min_);
      }
      was_clear_ = clear;
    }

    cmd_pub_->publish(cmd);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  double front_min_ = std::numeric_limits<double>::infinity();
  rclcpp::Time last_scan_time_;
  bool have_scan_ = false;
  bool was_clear_ = false;

  const double stop_distance_ = 1.0;             // m, measured from the lidar
  const double half_cone_ = 15.0 * M_PI / 180.0; // rad
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleStopNode>());
  rclcpp::shutdown();
  return 0;
}
