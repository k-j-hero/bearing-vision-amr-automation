cmake_minimum_required(VERSION 3.8)
project(bearing_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  config
  meshes
  models
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
