cmake_minimum_required(VERSION 3.8)
project(fr3_moveit_config_builder)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
