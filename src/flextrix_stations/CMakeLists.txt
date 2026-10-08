cmake_minimum_required(VERSION 3.8)
project(flextrix_dual_nodes)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)

ament_target_dependencies(cpp_node rclcpp std_msgs)

ament_python_install_package(${PROJECT_NAME})

install(
  TARGETS cpp_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS
    ${PROJECT_NAME}/python_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME python_node
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
