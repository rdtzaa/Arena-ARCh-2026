cmake_minimum_required(VERSION 3.8)
project(arch_excavation_arena)

find_package(ament_cmake REQUIRED)

# models/ and worlds/ are written by tools/generate_arena.py
install(DIRECTORY config launch models urdf worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS tools/drive_waypoints.py DESTINATION lib/${PROJECT_NAME})

# adds models/ to GZ_SIM_RESOURCE_PATH when the workspace is sourced
ament_environment_hooks(hooks/arch_excavation_arena.dsv)

ament_package()
