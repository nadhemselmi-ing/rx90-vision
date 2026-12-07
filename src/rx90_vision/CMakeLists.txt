cmake_minimum_required(VERSION 3.8)
project(rx90_vision)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/vision_node.py scripts/evaluation_vision.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
