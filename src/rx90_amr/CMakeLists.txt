cmake_minimum_required(VERSION 3.8)
project(rx90_amr)

find_package(ament_cmake REQUIRED)

# J13 : robot mobile (URDF, maillages CAO, parametres Nav2, launch)
install(DIRECTORY urdf meshes config launch
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/mission_amr.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
