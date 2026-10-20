cmake_minimum_required(VERSION 3.8)
project(flextrix_webgui)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY public launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
