cmake_minimum_required(VERSION 3.8)
project(ur3_cell_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf srdf scenes third_party
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
