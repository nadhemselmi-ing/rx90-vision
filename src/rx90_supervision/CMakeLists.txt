cmake_minimum_required(VERSION 3.8)
project(rx90_supervision)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config web
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/superviseur_node.py scripts/tableau_de_bord.py scripts/cote_a_cote.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
