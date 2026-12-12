#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"

using namespace std::chrono_literals;

class DriveNode : public rclcpp::Node
{
public:
  DriveNode() : Node("drive_node")
  {
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(
      "/model/vehicle_blue/cmd_vel", 10);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/model/vehicle_blue/odometry", 10,
      [this](nav_msgs::msg::Odometry::SharedPtr msg) {
        x_ = msg->pose.pose.position.x;
        y_ = msg->pose.pose.position.y;
        const auto & q = msg->pose.pose.orientation;
        yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        have_odom_ = true;
      });

    timer_ = create_wall_timer(50ms, [this]() { control_loop(); });
    RCLCPP_INFO(get_logger(), "drive_node started: driving a %.1f m square", side_length_);
  }

private:
  enum class State { WAIT, FORWARD, TURN, DONE };

  void control_loop()
  {
    geometry_msgs::msg::Twist cmd;  // all zeros = stop

    switch (state_) {
      case State::WAIT:
        if (have_odom_) { RCLCPP_INFO(get_logger(), "start: x=%.2f y=%.2f yaw=%.1f deg", x_, y_, yaw_ * 180.0 / M_PI); start_segment(); origin_x_ = x_; origin_y_ = y_; origin_yaw_ = yaw_; state_ = State::FORWARD; }
        break;

      case State::FORWARD: {
        double dist = std::hypot(x_ - start_x_, y_ - start_y_);
        if (dist < side_length_ - 0.01) {
          cmd.linear.x = std::clamp(1.0 * (side_length_ - dist), 0.05, 0.5);
        } else {
          start_segment();
          state_ = State::TURN;
          RCLCPP_INFO(get_logger(), "side %d done: x=%.2f y=%.2f yaw=%.1f deg", sides_done_ + 1, x_, y_, yaw_ * 180.0 / M_PI);
        }
        break;
      }

      case State::TURN: {
        double turned = std::fabs(angle_diff(yaw_, start_yaw_));
        if (turned < M_PI / 2.0 - 0.01) {
          cmd.angular.z = std::clamp(1.5 * (M_PI / 2.0 - turned), 0.1, 0.5);
        } else {
          sides_done_++;
          RCLCPP_INFO(get_logger(), "turn %d done: x=%.2f y=%.2f yaw=%.1f deg", sides_done_, x_, y_, yaw_ * 180.0 / M_PI);
          start_segment();
          state_ = (sides_done_ >= 4) ? State::DONE : State::FORWARD;
          if (state_ == State::DONE) {
            double pos_err = std::hypot(x_ - origin_x_, y_ - origin_y_);
            double yaw_err = angle_diff(yaw_, origin_yaw_) * 180.0 / M_PI;
            RCLCPP_INFO(get_logger(), "square complete: position error %.3f m, heading error %.1f deg", pos_err, yaw_err);
          }
        }
        break;
      }

      case State::DONE:
        break;
    }

    cmd_pub_->publish(cmd);
  }

  void start_segment() { start_x_ = x_; start_y_ = y_; start_yaw_ = yaw_; }

  static double angle_diff(double a, double b)
  {
    double d = a - b;
    while (d > M_PI) d -= 2.0 * M_PI;
    while (d < -M_PI) d += 2.0 * M_PI;
    return d;
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  State state_ = State::WAIT;
  bool have_odom_ = false;
  double x_ = 0.0, y_ = 0.0, yaw_ = 0.0;
  double start_x_ = 0.0, start_y_ = 0.0, start_yaw_ = 0.0;
  double origin_x_ = 0.0, origin_y_ = 0.0, origin_yaw_ = 0.0;
  int sides_done_ = 0;
  const double side_length_ = 2.0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DriveNode>());
  rclcpp::shutdown();
  return 0;
}
