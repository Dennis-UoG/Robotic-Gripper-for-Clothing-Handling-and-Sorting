cmake_minimum_required(VERSION 3.8)
project(gripper_control)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(serial_driver REQUIRED)
find_package(dynamixel_sdk REQUIRED)

# Generate C++ and Python code from the .msg file
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GripperCommand.msg"
)

include_directories(
  include
)

add_executable(tf02_driver_node src/tf02_driver_node.cpp)
ament_target_dependencies(tf02_driver_node
  rclcpp
  sensor_msgs
  serial_driver
)

add_executable(dynamixel_driver_node src/dynamixel_driver_node.cpp)
ament_target_dependencies(dynamixel_driver_node
  rclcpp
  std_msgs
  dynamixel_sdk
  ${PROJECT_NAME}__rosidl_typesupport_cpp
)

install(TARGETS
  tf02_driver_node
  dynamixel_driver_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

# Install Python scripts
install(PROGRAMS
  gripper_control_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()