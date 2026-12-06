cmake_minimum_required(VERSION 3.14)
project(amr_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

include_directories(include)

add_executable(ackermann_to_bicycle_controller src/ackermann_to_bicycle_controller.cpp)
target_link_libraries(ackermann_to_bicycle_controller PUBLIC
  rclcpp::rclcpp std_msgs::std_msgs sensor_msgs::sensor_msgs geometry_msgs::geometry_msgs nav_msgs::nav_msgs tf2_ros::tf2_ros)

add_executable(joystick_controller src/joystick_controller.cpp)
target_link_libraries(joystick_controller PUBLIC rclcpp::rclcpp std_msgs::std_msgs sensor_msgs::sensor_msgs geometry_msgs::geometry_msgs)

add_executable(user_command_to_cmdvel src/user_command_to_cmdvel.cpp)
target_link_libraries(user_command_to_cmdvel PUBLIC rclcpp::rclcpp geometry_msgs::geometry_msgs)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS
  ackermann_to_bicycle_controller
  joystick_controller
  user_command_to_cmdvel
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
