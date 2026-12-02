#include "amr_control/user_command_to_cmdvel.hpp"

#include <cmath>
#include <functional>
#include <memory>

UserCommandToCmdVel::UserCommandToCmdVel()
: Node{"user_command_to_cmdvel"}, track_width_{0.896}
{
  declare_parameter<double>("track_width", track_width_);
  declare_parameter<std::string>("user_command_topic", "/amr_tec1/user_command");
  declare_parameter<std::string>("cmd_vel_publish_topic", "/cmd_vel");

  track_width_ = get_parameter("track_width").as_double();
  const auto user_command_topic = get_parameter("user_command_topic").as_string();
  const auto cmd_vel_topic = get_parameter("cmd_vel_publish_topic").as_string();

  cmd_vel_publisher_ = create_publisher<geometry_msgs::msg::TwistStamped>(cmd_vel_topic, 1);
  user_command_subscription_ = create_subscription<geometry_msgs::msg::Vector3Stamped>(
    user_command_topic, 1,
    std::bind(&UserCommandToCmdVel::user_command_callback, this, std::placeholders::_1));

  RCLCPP_INFO(get_logger(), "track_width: %.6f", track_width_);
}

void UserCommandToCmdVel::user_command_callback(
  const geometry_msgs::msg::Vector3Stamped::SharedPtr msg)
{
  geometry_msgs::msg::TwistStamped twist;

  twist.header.stamp = msg->header.stamp;
  twist.header.frame_id = msg->header.frame_id;

  twist.twist.linear.x = msg->vector.x;
  twist.twist.angular.z = msg->vector.x * std::tan(msg->vector.y) / track_width_;
  cmd_vel_publisher_->publish(twist);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<UserCommandToCmdVel>());
  rclcpp::shutdown();
  return 0;
}
