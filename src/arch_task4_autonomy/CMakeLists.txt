cmake_minimum_required(VERSION 3.8)
project(arch_task4_autonomy)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME} action/ToolTask.action)
ament_export_dependencies(rosidl_default_runtime)

add_executable(sensor_adapter src/sensor_adapter.cpp)
target_compile_features(sensor_adapter PUBLIC cxx_std_17)
ament_target_dependencies(sensor_adapter rclcpp sensor_msgs livox_ros_driver2)
add_executable(clock_throttle src/clock_throttle.cpp)
ament_target_dependencies(clock_throttle rclcpp rosgraph_msgs)
install(TARGETS sensor_adapter clock_throttle DESTINATION lib/${PROJECT_NAME})

# task4_common.py is imported by the nodes next to it
install(PROGRAMS
  scripts/task4_common.py
  scripts/odom_twist_node.py
  scripts/obstacle_map_node.py
  scripts/excavator_placeholder.py
  scripts/mission_node.py
  scripts/nav2_startup.py
  scripts/referee_node.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY behavior_trees config launch rviz urdf DESTINATION share/${PROJECT_NAME})

ament_package()
