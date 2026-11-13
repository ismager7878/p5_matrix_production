#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from flextrix_msgs.msg import StationStatus # , PmcStatus, XbotStatusArray

from rclpy_message_converter import json_message_converter, message_converter
from rcl_interfaces.msg import ParameterValue
import json

class ESP_cmd(Node):
    def __init__(self):
        super().__init__("esp_cmd")

        self.status_publisher = self.create_publisher(
            String, "/station_esp/a401326602484881b0a2dae3b7a99bff/cmd", 10
        )

        self.declare_parameter("command", 30)

        self.status_publisher.publish(
            self.make_wifi_message(
                command=self.get_parameter("command").value,
            )
        )

    def make_wifi_message(self, command: str) -> String:
        self.get_logger().info(f"{command}")
        if command == 30:
            return String(data=json.dumps({"maintenance": '0'}))
        if command == 31:
            return String(data=json.dumps({"maintenance": '1'}))
        
        if command == 32:
            return String(data=json.dumps({"dispensing_side": 'A'}))
        if command == 33:
            return String(data=json.dumps({"dispensing_side": 'B'}))
        
        if command == 34:
            return String(data=json.dumps({"dispense": "1"}))

        if command == 35:
            return String(data=json.dumps({"dispense": "1", "dispensing_side": 'A'}))
        if command == 36:
            return String(data=json.dumps({"dispense": "1", "dispensing_side": 'B'}))

        if command == 39:
            return String(data=json.dumps({"char_test": ord('k')}))
        if command == 40:
            return String(data=json.dumps({"char_test": ord('0')}))


def main(args=None):
    rclpy.init(args=args)
    node = ESP_cmd()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()