#include "amr_control/amr_tec_controller.hpp"

#include <algorithm>
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace amr_control
{

controller_interface::CallbackReturn AmrTecController::on_init()
{
  try {
    auto_declare<std::string>("front_left_steering_joint", "front_left_steering_joint");
    auto_declare<std::string>("front_right_steering_joint", "front_right_steering_joint");
    auto_declare<std::string>("rear_left_wheel_joint", "rear_left_wheel_joint");
    auto_declare<std::string>("rear_right_wheel_joint", "rear_right_wheel_joint");

    auto_declare<double>("wheel_radius", 0.0);
    auto_declare<double>("max_steering_angle", 0.0);
    auto_declare<double>("max_velocity", 0.0);
    auto_declare<double>("wheelbase", 0.0);
    auto_declare<double>("track_width", 0.0);
    auto_declare<double>("timeout_duration", 1.0);
    auto_declare<std::string>("user_command_topic", "user_command");

    auto_declare<std::string>("odom_frame_id", "odom");
    auto_declare<std::string>("base_frame_id", "base_footprint");
    auto_declare<bool>("publish_tf", true);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception during on_init: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn AmrTecController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  tf_prefix_ = get_node()->get_parameter("tf_prefix").as_string();
  front_left_steering_joint_ = get_node()->get_parameter("front_left_steering_joint").as_string();
  front_right_steering_joint_ = get_node()->get_parameter("front_right_steering_joint").as_string();
  rear_left_wheel_joint_ = get_node()->get_parameter("rear_left_wheel_joint").as_string();
  rear_right_wheel_joint_ = get_node()->get_parameter("rear_right_wheel_joint").as_string();

  wheel_radius_ = get_node()->get_parameter("wheel_radius").as_double();
  max_steering_angle_ = get_node()->get_parameter("max_steering_angle").as_double();
  max_velocity_ = get_node()->get_parameter("max_velocity").as_double();
  wheelbase_ = get_node()->get_parameter("wheelbase").as_double();
  track_width_ = get_node()->get_parameter("track_width").as_double();
  timeout_duration_ = get_node()->get_parameter("timeout_duration").as_double();
  user_command_topic_ = get_node()->get_parameter("user_command_topic").as_string();

  odom_frame_id_ = get_node()->get_parameter("odom_frame_id").as_string();
  base_frame_id_ = get_node()->get_parameter("base_frame_id").as_string();
  publish_tf_ = get_node()->get_parameter("publish_tf").as_bool();

  if (wheel_radius_ <= 0.0 || wheelbase_ <= 0.0 || track_width_ <= 0.0) {
    RCLCPP_ERROR(get_node()->get_logger(), "Vehicle dimensions must be strictly positive.");
    return controller_interface::CallbackReturn::ERROR;
  }

  user_command_sub_ = get_node()->create_subscription<geometry_msgs::msg::Vector3Stamped>(
    user_command_topic_, rclcpp::SystemDefaultsQoS(),
    std::bind(&AmrTecController::user_command_callback, this, std::placeholders::_1));

  auto odom_pub = get_node()->create_publisher<nav_msgs::msg::Odometry>(
    "~/odom", rclcpp::SystemDefaultsQoS());
  rt_odom_pub_ = std::make_shared<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>(
    odom_pub);

  if (publish_tf_) {
    auto tf_pub = get_node()->create_publisher<tf2_msgs::msg::TFMessage>(
      "/tf", rclcpp::SystemDefaultsQoS());
    rt_tf_pub_ = std::make_shared<realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>>(
      tf_pub);
    rt_tf_pub_->msg_.transforms.resize(1);
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
AmrTecController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names = {
    tf_prefix_ + front_left_steering_joint_ + "/" + hardware_interface::HW_IF_POSITION,
    tf_prefix_ + front_right_steering_joint_ + "/" + hardware_interface::HW_IF_POSITION,
    tf_prefix_ + rear_left_wheel_joint_ + "/" + hardware_interface::HW_IF_VELOCITY,
    tf_prefix_ + rear_right_wheel_joint_ + "/" + hardware_interface::HW_IF_VELOCITY
  };
  return config;
}

controller_interface::InterfaceConfiguration
AmrTecController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names = {
    tf_prefix_ + front_left_steering_joint_ + "/" + hardware_interface::HW_IF_POSITION,
    tf_prefix_ + front_right_steering_joint_ + "/" + hardware_interface::HW_IF_POSITION,
    tf_prefix_ + rear_left_wheel_joint_ + "/" + hardware_interface::HW_IF_VELOCITY,
    tf_prefix_ + rear_right_wheel_joint_ + "/" + hardware_interface::HW_IF_VELOCITY
  };
  return config;
}

controller_interface::CallbackReturn AmrTecController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Reset command buffer and pose on activation
  CommandData zero_cmd{0.0, 0.0, get_node()->now()};
  rt_command_buffer_.writeFromNonRT(zero_cmd);

  x_ = 0.0;
  y_ = 0.0;
  theta_ = 0.0;

  // Ensure initial command interfaces are zeroed
  for (auto & interface : command_interfaces_) {
    interface.set_value(0.0);
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn AmrTecController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  for (auto & interface : command_interfaces_) {
    interface.set_value(0.0);
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

void AmrTecController::user_command_callback(
  const geometry_msgs::msg::Vector3Stamped::SharedPtr msg)
{
  CommandData cmd;
  cmd.velocity = std::clamp(msg->vector.x, -max_velocity_, max_velocity_);
  cmd.steering_angle = std::clamp(msg->vector.y, -max_steering_angle_, max_steering_angle_);
  cmd.stamp = msg->header.stamp;
  rt_command_buffer_.writeFromNonRT(cmd);
}

std::pair<double, double> AmrTecController::ackermann_steering_angle(
  double steering_angle) const
{
  double left_wheel_angle{0.0};
  double right_wheel_angle{0.0};

  if (std::abs(steering_angle) > 1e-3) {
    const double sin_angle = std::sin(std::abs(steering_angle));
    const double cos_angle = std::cos(std::abs(steering_angle));

    if (steering_angle > 0.0) {
      left_wheel_angle = std::atan(
        (2.0 * wheelbase_ * sin_angle) /
        (2.0 * wheelbase_ * cos_angle - track_width_ * sin_angle));
      right_wheel_angle = std::atan(
        (2.0 * wheelbase_ * sin_angle) /
        (2.0 * wheelbase_ * cos_angle + track_width_ * sin_angle));
    } else {
      left_wheel_angle = -std::atan(
        (2.0 * wheelbase_ * sin_angle) /
        (2.0 * wheelbase_ * cos_angle + track_width_ * sin_angle));
      right_wheel_angle = -std::atan(
        (2.0 * wheelbase_ * sin_angle) /
        (2.0 * wheelbase_ * cos_angle - track_width_ * sin_angle));
    }
  }

  return {left_wheel_angle, right_wheel_angle};
}

std::pair<double, double> AmrTecController::rear_differential_velocity(
  double velocity, double steering_angle) const
{
  double left_wheel_velocity{velocity};
  double right_wheel_velocity{velocity};

  if (std::abs(steering_angle) > 1e-3) {
    const double turning_radius = wheelbase_ / std::tan(std::abs(steering_angle));
    const double vehicle_angular_velocity = velocity / turning_radius;

    const double inner_radius = turning_radius - (track_width_ / 2.0);
    const double outer_radius = turning_radius + (track_width_ / 2.0);

    if (steering_angle > 0.0) {
      left_wheel_velocity = vehicle_angular_velocity * inner_radius;
      right_wheel_velocity = vehicle_angular_velocity * outer_radius;
    } else {
      left_wheel_velocity = vehicle_angular_velocity * outer_radius;
      right_wheel_velocity = vehicle_angular_velocity * inner_radius;
    }

    const double max_wheel_vel = std::max(
      std::abs(left_wheel_velocity), std::abs(right_wheel_velocity));
    if (max_wheel_vel > max_velocity_) {
      const double scale = max_velocity_ / max_wheel_vel;
      left_wheel_velocity *= scale;
      right_wheel_velocity *= scale;
    }
  }

  return {left_wheel_velocity, right_wheel_velocity};
}

controller_interface::return_type AmrTecController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  // 1. Read latest command from RT buffer and check timeout
  const auto current_cmd = *rt_command_buffer_.readFromRT();
  double target_vel = current_cmd.velocity;
  double target_steer = current_cmd.steering_angle;

  if ((time - current_cmd.stamp).seconds() > timeout_duration_) {
    target_vel = 0.0;
    target_steer = 0.0;
  }

  // 2. Compute and write actuator commands (order matches command_interface_configuration)
  const auto [left_steer, right_steer] = ackermann_steering_angle(target_steer);
  const auto [left_vel, right_vel] = rear_differential_velocity(target_vel, target_steer);

  command_interfaces_[0].set_value(left_steer);
  command_interfaces_[1].set_value(right_steer);
  command_interfaces_[2].set_value(left_vel / wheel_radius_);
  command_interfaces_[3].set_value(right_vel / wheel_radius_);

  // 3. Read measured hardware states (order matches state_interface_configuration)
  const double meas_steer_left = state_interfaces_[0].get_value();
  const double meas_steer_right = state_interfaces_[1].get_value();
  const double meas_omega_left = state_interfaces_[2].get_value();
  const double meas_omega_right = state_interfaces_[3].get_value();

  // 4. Integrate and publish closed-loop odometry
  update_and_publish_odometry(
    time, period.seconds(),
    meas_omega_left * wheel_radius_,
    meas_omega_right * wheel_radius_,
    meas_steer_left,
    meas_steer_right);

  return controller_interface::return_type::OK;
}

void AmrTecController::update_and_publish_odometry(
  const rclcpp::Time & time, double dt,
  double meas_v_left, double meas_v_right,
  double meas_steer_left, double meas_steer_right)
{
  const double linear_velocity = 0.5 * (meas_v_left + meas_v_right);

  // Invert Ackermann geometry to recover virtual center bicycle steering angle
  double virtual_steering_angle{0.0};
  const double avg_cot = 0.5 * (
    (1.0 / std::tan(meas_steer_left)) + (1.0 / std::tan(meas_steer_right)));
  if (std::abs(meas_steer_left) > 1e-4 && std::abs(meas_steer_right) > 1e-4 &&
    std::abs(avg_cot) > 1e-4)
  {
    virtual_steering_angle = std::atan(1.0 / avg_cot);
  }

  const double angular_velocity =
    (linear_velocity / wheelbase_) * std::tan(virtual_steering_angle);

  if (dt > 0.0 && dt < 1.0) {
    const double mid_theta = theta_ + 0.5 * angular_velocity * dt;
    x_ += linear_velocity * std::cos(mid_theta) * dt;
    y_ += linear_velocity * std::sin(mid_theta) * dt;
    theta_ = std::atan2(
      std::sin(theta_ + angular_velocity * dt),
      std::cos(theta_ + angular_velocity * dt));
  }

  const double qz = std::sin(theta_ / 2.0);
  const double qw = std::cos(theta_ / 2.0);

  if (publish_tf_ && rt_tf_pub_ && rt_tf_pub_->trylock()) {
    auto & t = rt_tf_pub_->msg_.transforms[0];
    t.header.stamp = time;
    t.header.frame_id = tf_prefix_ + odom_frame_id_;
    t.child_frame_id = tf_prefix_ + base_frame_id_;
    t.transform.translation.x = x_;
    t.transform.translation.y = y_;
    t.transform.translation.z = 0.0;
    t.transform.rotation.x = 0.0;
    t.transform.rotation.y = 0.0;
    t.transform.rotation.z = qz;
    t.transform.rotation.w = qw;
    rt_tf_pub_->unlockAndPublish();
  }

  if (rt_odom_pub_ && rt_odom_pub_->trylock()) {
    auto & odom = rt_odom_pub_->msg_;
    odom.header.stamp = time;
    odom.header.frame_id = tf_prefix_ + odom_frame_id_;
    odom.child_frame_id = tf_prefix_ + base_frame_id_;
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.orientation.z = qz;
    odom.pose.pose.orientation.w = qw;

    odom.pose.covariance[0] = 0.01;
    odom.pose.covariance[7] = 0.01;
    odom.pose.covariance[35] = 0.03;

    odom.twist.twist.linear.x = linear_velocity;
    odom.twist.twist.angular.z = angular_velocity;
    odom.twist.covariance[0] = 0.01;
    odom.twist.covariance[35] = 0.03;

    rt_odom_pub_->unlockAndPublish();
  }
}

}  // namespace amr_control

PLUGINLIB_EXPORT_CLASS(
  amr_control::AmrTecController,
  controller_interface::ControllerInterface)
