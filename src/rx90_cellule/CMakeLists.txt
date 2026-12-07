cmake_minimum_required(VERSION 3.8)
project(rx90_cellule)

find_package(ament_cmake REQUIRED)

# Monde, modeles des articles, launch, parametres, configuration RViz
install(DIRECTORY worlds models launch config rviz cartes
  DESTINATION share/${PROJECT_NAME})

# Noeuds Python
install(PROGRAMS scripts/convoyeur_node.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
