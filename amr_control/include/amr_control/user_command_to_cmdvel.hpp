#ifndef USER_COMMAND_TO_CMDVEL_HPP
#define USER_COMMAND_TO_CMDVEL_HPP

#include <string>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

// Inverse of CmdVelToUserCommand: user_command.x = velocity, user_command.y = steering angle.
class UserCommandToCmdVel : public rclcpp::Node
{
public:
  UserCommandToCmdVel();

private:
  void user_command_callback(const geometry_msgs::msg::Vector3Stamped::SharedPtr msg);

  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr user_command_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_publisher_;

  double track_width_;
};

#endif  // USER_COMMAND_TO_CMDVEL_HPP
