cmake_minimum_required(VERSION 3.8)
project(ur_moveit_config_builder)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config srdf DESTINATION share/${PROJECT_NAME})

ament_package()
