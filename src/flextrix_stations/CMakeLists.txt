cmake_minimum_required(VERSION 3.8)
project(flextrix_stations)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(flextrix_msgs REQUIRED)

#ament_target_dependencies(cpp_node rclcpp std_msgs)

ament_python_install_package(${PROJECT_NAME})

install(
  PROGRAMS
    ${PROJECT_NAME}/generic_station_controller.py
    ${PROJECT_NAME}/KukaC3Driver.py
    ${PROJECT_NAME}/gripper_interface.py
  DESTINATION lib/${PROJECT_NAME}
)

install (
  PROGRAMS
    ${PROJECT_NAME}/load_unload_station_controller.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME  loading_unload_station_controller
)

install (
  PROGRAMS
    ${PROJECT_NAME}/fuse_station_controller.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME  fuse_station_controller
)

install (
  PROGRAMS
    ${PROJECT_NAME}/pcb_robot_station_controller.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME pcb_robot_station_controller
)


install (
  PROGRAMS
    ${PROJECT_NAME}/pcb_station_controller.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME pcb_station_controller
)

install(
  PROGRAMS
    ${PROJECT_NAME}/laser_station_controller.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME laser_station_controller
)

install(
  PROGRAMS
    ${PROJECT_NAME}/station_manager_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME station_manager
)

install(
  PROGRAMS
    ${PROJECT_NAME}/gripper_interface.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME gripper_interface
)

install(
  PROGRAMS
    ${PROJECT_NAME}/test_station.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME test_station
)

install(
  PROGRAMS
    ${PROJECT_NAME}/pcb_station_dispense_B.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME pcb_station_dispense_B
)

install(
  PROGRAMS
    ${PROJECT_NAME}/pcb_station.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME pcb_station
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
