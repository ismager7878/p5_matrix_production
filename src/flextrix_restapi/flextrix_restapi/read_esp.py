#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from flextrix_msgs.msg import StationStatus # , PmcStatus, XbotStatusArray

from rclpy_message_converter import json_message_converter, message_converter
from rcl_interfaces.msg import ParameterValue
import json

class ReadESP(Node):
    def __init__(self):
        super().__init__("read_esp")

        self.status_subscription = self.create_subscription(
                    StationStatus, "/station_esp/a401326602484881b0a2dae3b7a99bff/return", self.status_callback, 10
        )

        self.current_ParameterValue = ParameterValue()

    def status_callback(self, msg):
        self.log_station_status("/station_esp/a401326602484881b0a2dae3b7a99bff/return", msg)

    def log_station_status(self, topic, msg):
        message_json = json_message_converter.convert_ros_message_to_json(msg)
        message_dict = message_converter.convert_ros_message_to_dictionary(msg)
        #self.get_logger().info(f"Time: {message_dict['stamp']}, \t State: {message_dict['state']}") # Received {topic}: 

        message_string = [""] * 3
        for i in range(0,3):
            self.current_ParameterValue.type = message_dict["signals"][i]["value"]["type"]
            self.current_ParameterValue.string_value = message_dict["signals"][i]["value"]["string_value"]

            message_string[i] = self.current_ParameterValue.string_value

        self.get_logger().info(f"{message_string[0]}, {message_string[1]}, {message_string[2]}")

        #message = self.make_dispensing_side_message("1", "B")

        #self.status_publisher.publish(message)

def main(args=None):
    rclpy.init(args=args)
    node = ReadESP()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()