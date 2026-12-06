#ifndef AMR_CONTROL__AMR_TEC_CONTROLLER_HPP_
#define AMR_CONTROL__AMR_TEC_CONTROLLER_HPP_

#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

namespace amr_control
{
struct CommandData
{
  double velocity{0.0};
  double steering_angle{0.0};
  rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
};
class AmrTecController : public controller_interface::ControllerInterface
{
public:
  AmrTecController() = default;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override; 

  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  std::pair<double, double> ackermann_steering_angle(double steering_angle) const;
  std::pair<double, double> rear_differential_velocity(
    double velocity, double steering_angle) const;
  void user_command_callback(const geometry_msgs::msg::Vector3Stamped::SharedPtr msg);
  void update_and_publish_odometry(
    const rclcpp::Time & time, double dt,
    double meas_v_left, double meas_v_right,
    double meas_steer_left, double meas_steer_right);

  std::string tf_prefix_;  
  // Joint names
  std::string front_left_steering_joint_;
  std::string front_right_steering_joint_;
  std::string rear_left_wheel_joint_;
  std::string rear_right_wheel_joint_;

  // Vehicle & control parameters
  double wheel_radius_{0.0};
  double max_steering_angle_{0.0};
  double max_velocity_{0.0};
  double wheelbase_{0.0};
  double track_width_{0.0};
  double timeout_duration_{1.0};  // seconds
  std::string user_command_topic_;

  // Odometry parameters & state
  std::string odom_frame_id_;
  std::string base_frame_id_;
  bool publish_tf_{true};
  double x_{0.0};
  double y_{0.0};
  double theta_{0.0};

  // Real-time safe communication
  realtime_tools::RealtimeBuffer<CommandData> rt_command_buffer_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr user_command_sub_;

  std::shared_ptr<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>> rt_odom_pub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>> rt_tf_pub_;
};
}  // namespace amr_control
#endif  // AMR_CONTROL__ACKERMANN_BICYCLE_CONTROLLER_HPP_