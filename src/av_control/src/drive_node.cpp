#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"

using namespace std::chrono_literals;

class DriveNode : public rclcpp::Node
{
public:
  DriveNode() : Node("drive_node")
  {
    publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(
      "/model/vehicle_blue/cmd_vel", 10);

    timer_ = this->create_wall_timer(100ms, [this]() {
      geometry_msgs::msg::Twist cmd;
      cmd.linear.x = 0.5;   // forward speed, m/s
      cmd.angular.z = 0.3;  // turn rate, rad/s
      publisher_->publish(cmd);
    });

    RCLCPP_INFO(this->get_logger(), "drive_node started");
  }

private:
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DriveNode>());
  rclcpp::shutdown();
  return 0;
}
