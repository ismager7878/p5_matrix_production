cmake_minimum_required(VERSION 3.8)
project(flextrix_description)

# find dependencies
find_package(rclcpp REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)

install(
  DIRECTORY config meshes urdf rviz src launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()