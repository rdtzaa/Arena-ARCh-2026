cmake_minimum_required(VERSION 3.8)
project(rover_steering_v1)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch meshes urdf
  DESTINATION share/${PROJECT_NAME}/
)

# lets Gazebo resolve package://rover_steering_v1/meshes/... when the workspace is sourced
ament_environment_hooks(hooks/rover_steering_v1.dsv)

ament_package()
