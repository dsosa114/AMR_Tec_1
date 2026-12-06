#include "amr_control/ackermann_to_bicycle_controller.hpp"

VehicleController::VehicleController(const double timer_period, const double timeout_duration)
: Node{"vehicle_controller"},
  timeout_duration_{timeout_duration},
  last_command_time_{get_clock()->now()},
  last_odom_time_{get_clock()->now()},
  wheel_radius_{0.0},
  max_steering_angle_{0.0},
  max_velocity_{0.0},
  wheelbase_{0.0},
  track_width_{0.0},
  x_{0.0},
  y_{0.0},
  theta_{0.0},
  steering_angle_{0.0},
  velocity_{0.0},
  wheel_angular_velocity_{0.0, 0.0},
  wheel_steering_angle_{0.0, 0.0}
{
  // Declare the used parameters
  declare_parameter<double>("wheel_radius", 0.0);
  declare_parameter<double>("max_steering_angle", 0.0);
  declare_parameter<double>("max_velocity", 0.0);
  declare_parameter<double>("wheelbase", 0.0);
  declare_parameter<double>("track_width", 0.0);
  declare_parameter<std::string>("user_command_topic", "user_command");
  declare_parameter<std::string>("odom_frame_id", "odom");
  declare_parameter<std::string>("base_frame_id", "base_footprint");
  declare_parameter<bool>("publish_tf", true);
  // Get parameters on startup
  get_parameter("wheel_radius", wheel_radius_);
  get_parameter("max_steering_angle", max_steering_angle_);
  get_parameter("max_velocity", max_velocity_);
  get_parameter("wheelbase", wheelbase_);
  get_parameter("track_width", track_width_);
  get_parameter("user_command_topic", user_command_topic_);
  get_parameter("odom_frame_id", odom_frame_id_);
  get_parameter("base_frame_id", base_frame_id_);
  get_parameter("publish_tf", publish_tf_);

  // Subscribers
  user_command_subscriber_ = create_subscription<geometry_msgs::msg::Vector3Stamped>(
    user_command_topic_, 10,
    std::bind(&VehicleController::user_command_callback, this, std::placeholders::_1));

  // Publishers & TF Broadcaster
  position_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
    "forward_position_controller/commands", 10);

  velocity_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
    "forward_velocity_controller/commands", 10);

  odom_publisher_ = create_publisher<nav_msgs::msg::Odometry>(
    "odom", 10);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  // Timer loop
  timer_ = create_wall_timer(
    std::chrono::duration<double>(timer_period),
    std::bind(&VehicleController::timer_callback, this));
}

std::pair<double, double> VehicleController::ackermann_steering_angle()
// double VehicleController::ackermann_steering_angle()
{
  double left_wheel_angle{0.0};
  double right_wheel_angle{0.0};

  // Steering angle is not zero nor too small
  if (abs(steering_angle_) > 1e-3) {
    const double sin_angle = sin(abs(steering_angle_));
    const double cos_angle = cos(abs(steering_angle_));

    if (steering_angle_ > 0.0) {
      // Left and right wheel angles when steering left
      left_wheel_angle = atan(
        (2 * wheelbase_ * sin_angle) /
        (2 * wheelbase_ * cos_angle - track_width_ * sin_angle));

      right_wheel_angle = atan(
        (2 * wheelbase_ * sin_angle) /
        (2 * wheelbase_ * cos_angle + track_width_ * sin_angle));
    } else {
      // Left and right wheel angles when steering right (mirror left with negative signs)
      left_wheel_angle = -atan(
        (2 * wheelbase_ * sin_angle) /
        (2 * wheelbase_ * cos_angle + track_width_ * sin_angle));

      right_wheel_angle = -atan(
        (2 * wheelbase_ * sin_angle) /
        (2 * wheelbase_ * cos_angle - track_width_ * sin_angle));
    }
  }

  return std::make_pair(left_wheel_angle, right_wheel_angle);
  // return (left_wheel_angle + right_wheel_angle)/2;
}

std::pair<double, double> VehicleController::rear_differential_velocity()
{
  double left_wheel_velocity{velocity_};
  double right_wheel_velocity{velocity_};

  // Steering angle is not zero nor too small
  if (abs(steering_angle_) > 1e-3) {
    // Calculate turning radius and angular velocity
    const double turning_radius = wheelbase_ / tan(abs(steering_angle_));  // [m]
    const double vehicle_angular_velocity = velocity_ / turning_radius;     // [rad/s]

    // Compute inner and outer wheel radius
    const double inner_radius = turning_radius - (track_width_ / 2.0);
    const double outer_radius = turning_radius + (track_width_ / 2.0);

    if (steering_angle_ > 0.0) {
      // Vehicle turning left
      left_wheel_velocity = vehicle_angular_velocity * inner_radius;
      right_wheel_velocity = vehicle_angular_velocity * outer_radius;
    } else {
      // Vehicle turning right
      left_wheel_velocity = vehicle_angular_velocity * outer_radius;
      right_wheel_velocity = vehicle_angular_velocity * inner_radius;
    }

    // Determine the maximum wheel velocity
    const double max_wheel_velocity = std::max(
      abs(left_wheel_velocity),
      abs(right_wheel_velocity));

    // Scale both wheel velocities proportionally if the maximum is exceeded
    if (max_wheel_velocity > max_velocity_) {
      const double scaling_factor = max_velocity_ / max_wheel_velocity;
      left_wheel_velocity *= scaling_factor;
      right_wheel_velocity *= scaling_factor;
    }
  }

  return std::make_pair(right_wheel_velocity, left_wheel_velocity);
}

void VehicleController::update_and_publish_odometry(
  const rclcpp::Time & current_time, const double dt)
{
  // Recover actual linear velocity at rear-axle center (accounts for differential scaling)
  const double v_right = wheel_angular_velocity_[0] * wheel_radius_;
  const double v_left = wheel_angular_velocity_[1] * wheel_radius_;
  const double linear_velocity = 0.5 * (v_right + v_left);

  // Ackermann bicycle model angular velocity
  double angular_velocity{0.0};
  if (wheelbase_ > 1e-6 && std::abs(steering_angle_) > 1e-3) {
    angular_velocity = (linear_velocity / wheelbase_) * std::tan(steering_angle_);
  }

  // Runge-Kutta 2nd-order (midpoint) integration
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

  // 1. Broadcast TF (odom -> base_footprint)
  if (publish_tf_) {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = current_time;
    t.header.frame_id = odom_frame_id_;
    t.child_frame_id = base_frame_id_;
    t.transform.translation.x = x_;
    t.transform.translation.y = y_;
    t.transform.translation.z = 0.0;
    t.transform.rotation.x = 0.0;
    t.transform.rotation.y = 0.0;
    t.transform.rotation.z = qz;
    t.transform.rotation.w = qw;

    tf_broadcaster_->sendTransform(t);
  }

  // 2. Publish /odom message
  nav_msgs::msg::Odometry odom;
  odom.header.stamp = current_time;
  odom.header.frame_id = odom_frame_id_;
  odom.child_frame_id = base_frame_id_;

  odom.pose.pose.position.x = x_;
  odom.pose.pose.position.y = y_;
  odom.pose.pose.position.z = 0.0;
  odom.pose.pose.orientation.x = 0.0;
  odom.pose.pose.orientation.y = 0.0;
  odom.pose.pose.orientation.z = qz;
  odom.pose.pose.orientation.w = qw;

  // Diagonal pose covariance (x, y, z, roll, pitch, yaw)
  odom.pose.covariance[0] = 0.01;
  odom.pose.covariance[7] = 0.01;
  odom.pose.covariance[14] = 1e6;
  odom.pose.covariance[21] = 1e6;
  odom.pose.covariance[28] = 1e6;
  odom.pose.covariance[35] = 0.03;

  // Body-frame velocities in child_frame_id
  odom.twist.twist.linear.x = linear_velocity;
  odom.twist.twist.linear.y = 0.0;
  odom.twist.twist.angular.z = angular_velocity;

  // Diagonal twist covariance (vx, vy, vz, vroll, vpitch, vyaw)
  odom.twist.covariance[0] = 0.01;
  odom.twist.covariance[7] = 1e6;
  odom.twist.covariance[14] = 1e6;
  odom.twist.covariance[21] = 1e6;
  odom.twist.covariance[28] = 1e6;
  odom.twist.covariance[35] = 0.03;

  odom_publisher_->publish(odom);
}

void VehicleController::timer_callback()
{
  const auto current_time{get_clock()->now()};
  const double dt = (current_time - last_odom_time_).seconds();
  last_odom_time_ = current_time;

  const auto command_elapsed_time{(current_time - last_command_time_).nanoseconds()};

  // Reset steering angle and velocity to zero if timeout
  if (command_elapsed_time > timeout_duration_) {
    velocity_ = 0.0;
    steering_angle_ = 0.0;
    wheel_steering_angle_ = {0.0, 0.0};
    wheel_angular_velocity_ = {0.0, 0.0};
  }

  // Publish steering position
  std_msgs::msg::Float64MultiArray position_msg;
  position_msg.data = wheel_steering_angle_;
  position_publisher_->publish(position_msg);

  // Publish wheels velocity
  std_msgs::msg::Float64MultiArray velocity_msg;
  velocity_msg.data = wheel_angular_velocity_;
  velocity_publisher_->publish(velocity_msg);

  // Integrate kinematics and publish /odom + TF
  update_and_publish_odometry(current_time, dt);
}

void VehicleController::user_command_callback(
  const geometry_msgs::msg::Vector3Stamped::SharedPtr msg)
{
  last_command_time_ = msg->header.stamp;  // Update timestamp

  if (msg->vector.x > max_velocity_) {
    velocity_ = max_velocity_;
  } else if (msg->vector.x < -max_velocity_) {
    velocity_ = -max_velocity_;
  } else {
    velocity_ = msg->vector.x;
  }

  if (msg->vector.y > max_steering_angle_) {
    steering_angle_ = max_steering_angle_;
  } else if (msg->vector.y < -max_steering_angle_) {
    steering_angle_ = -max_steering_angle_;
  } else {
    steering_angle_ = msg->vector.y;
  }
  const auto wheel_velocity{rear_differential_velocity()};

  // Convert wheel linear velocity to wheel angular velocity
  wheel_angular_velocity_ = {(wheel_velocity.first / wheel_radius_),
    (wheel_velocity.second / wheel_radius_)};

  const auto wheel_angles{ackermann_steering_angle()};
  wheel_steering_angle_ = {wheel_angles.first, wheel_angles.second};
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VehicleController>());
  rclcpp::shutdown();
  return 0;
}
