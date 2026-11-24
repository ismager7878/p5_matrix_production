cmake_minimum_required(VERSION 3.8)
project(flextrix_restapi)

find_package(rclcpp REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS 
    flextrix_restapi/read_esp.py
    flextrix_restapi/esp_cmd.py
    flextrix_restapi/esp_cmd_array.py
    flextrix_restapi/pcb_dispense.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()