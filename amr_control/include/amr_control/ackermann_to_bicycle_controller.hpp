#ifndef VEHICLE_CONTROLLER_HPP
#define VEHICLE_CONTROLLER_HPP

#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>

class VehicleController : public rclcpp::Node
{

public:
  VehicleController(const double timer_period = 1e-2, const double timeout_duration = 1e9);

private:
  /**
   * @brief Calculates the steering angles for the left and right wheels using the
   * Ackermann steering geometry.
   *
   * @details This function computes the angles for the left and right front wheels based on the
   * input steering angle and the vehicle's dimensions:
   * - `wheelbase_` (distance between front and rear axles).
   * - `track_width_` (distance between the left and right wheels).
   *
   * @return A pair of left and right steering angles [rad].
   */
  std::pair<double, double> ackermann_steering_angle();
  // double ackermann_steering_angle();

  /**
   * @brief Calculates the rear differential wheel velocities for a vehicle with a rear
   * differential axle, considering the steering angle and limiting the velocities to a maximum
   * allowable value.
   *
   * @details This function computes rear wheel velocities based on Ackermann steering geometry:
   * - Both wheels have the same velocity for straight-line motion.
   * - For turning, it computes individual wheel velocities based on the turning radius.
   * - If any wheel velocity exceeds the maximum velocity, both are scaled proportionally.
   *
   * @return A pair of left and right wheel velocities [m/s].
   */
  std::pair<double, double> rear_differential_velocity();
  // std::tuple<double, double, double> rear_differential_velocity();
  /**
   * @brief Periodically checks for timeout and publishes steering angles and wheel velocities.
   *
   * @details This timer callback checks if a timeout has occurred since the last received
   * message for desired steering angle or velocity. If a timeout is detected, it resets
   * the wheel steering angles and angular velocities to zero. The function also
   * publishes the current steering positions and wheel velocities to the appropriate topics.
   */
  void timer_callback();

  /**
   * @brief Callback function for receiving and handling desired user commands.
   *
   * @details This callback updates the vehicle velocity and steering angele based on the input message and clamps
   * the values to the maximum allowable velocity and steering angle. The function calculates the wheel
   * velocities based on the rear differential model and updates the internal state
   * with the corresponding angular velocities of the wheels.
   *
   * @param msg A shared pointer to the incoming message containing the velocity [m/s] and steering_angle [rad].
   */
  void user_command_callback(const geometry_msgs::msg::Vector3Stamped::SharedPtr msg);

  /**
   * @brief Updates the odometry information and publishes it to the appropriate topic.
   *
   * @details This function calculates the vehicle's position and orientation based on the
   * current wheel velocities and steering angles. It updates the odometry message with
   * the new position, orientation, and velocity information, and publishes it to the
   * odometry topic. The function also broadcasts the transform from the odom frame to
   * the base_link frame for use in other parts of the system.
   *
   * @param current_time The current time used for timestamping the odometry message.
   * @param dt The time difference since the last odometry update [s].
   */
  void update_and_publish_odometry(const rclcpp::Time & current_time, double dt);

  double timeout_duration_;
  rclcpp::Time last_command_time_;
  rclcpp::Time last_odom_time_;

  double wheel_radius_;
  double max_steering_angle_;
  double max_velocity_;
  double wheelbase_;
  double track_width_;
  std::string user_command_topic_;

  // Odometry frame parameters and state
  std::string odom_frame_id_;
  std::string base_frame_id_;
  bool publish_tf_;
  double x_;
  double y_;
  double theta_;

  double steering_angle_;
  double velocity_;

  std::vector<double> wheel_angular_velocity_;
  std::vector<double> wheel_steering_angle_;

  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr user_command_subscriber_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr position_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr velocity_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

#endif  // VEHICLE_CONTROLLER_HPP
