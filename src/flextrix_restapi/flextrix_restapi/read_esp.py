#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from flextrix_msgs.msg import StationStatus # , PmcStatus, XbotStatusArray

from rclpy_message_converter import json_message_converter, message_converter

class ReadESP(Node):
    def __init__(self):
        super().__init__("read_esp")

        self.status_subscription = self.create_subscription(
                    StationStatus, "/topic", self.status_callback, 10
        )

    def status_callback(self, msg):
        self.log_station_status("/topic", msg)

    def log_station_status(self, topic, msg):
        message_json = json_message_converter.convert_ros_message_to_json(msg)
        message_dict = message_converter.convert_ros_message_to_dictionary(msg)
        self.get_logger().info(f"Time: {message_dict['stamp']}, \t State: {message_dict['state']}") # Received {topic}: 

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