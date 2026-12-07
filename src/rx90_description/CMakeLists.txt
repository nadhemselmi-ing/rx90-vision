cmake_minimum_required(VERSION 3.8)
project(rx90_description)

find_package(ament_cmake REQUIRED)

# Copie des dossiers dans install/rx90_description/share/rx90_description
install(DIRECTORY urdf launch rviz config meshes
  DESTINATION share/${PROJECT_NAME})

ament_package()