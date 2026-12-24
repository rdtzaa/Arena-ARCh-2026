cmake_minimum_required(VERSION 3.8)
project(arch_arena)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch models worlds DESTINATION share/${PROJECT_NAME})

# adds models/ to GZ_SIM_RESOURCE_PATH when the workspace is sourced
ament_environment_hooks(hooks/arch_arena.dsv)

ament_package()
