#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from flextrix_msgs.msg import StationStatus, ParamValue # , PmcStatus, XbotStatusArray

from rclpy_message_converter import json_message_converter, message_converter
import json

class ReadESP(Node):
    def __init__(self):
        super().__init__("read_esp")

        self.status_subscription = self.create_subscription(
                    StationStatus, "/station_esp/a401326602484881b0a2dae3b7a99bff/return", self.status_callback, 10
        )

        self.current_ParamValue = ParamValue()

    def status_callback(self, msg):
        self.log_station_status("/station_esp/a401326602484881b0a2dae3b7a99bff/return", msg)

    def log_station_status(self, topic, msg):
        message_json = json_message_converter.convert_ros_message_to_json(msg)
        message_dict = message_converter.convert_ros_message_to_dictionary(msg)
        #self.get_logger().info(f"Time: {message_dict['stamp']}, \t State: {message_dict['state']}") # Received {topic}: 

        message_bool = [False] * 1
        for i in range(0,1):
            self.current_ParamValue.type = message_dict["signals"][i]["value"]["type"]
            self.current_ParamValue.bool_value = message_dict["signals"][i]["value"]["bool_value"]
        
            message_bool[i] = self.current_ParamValue.bool_value

        message_int = [0] * 1
        for i in range(0,1):
            self.current_ParamValue.type = message_dict["signals"][i+1]["value"]["type"]
            self.current_ParamValue.integer_value = message_dict["signals"][i+1]["value"]["integer_value"]
                
            message_int[i] = self.current_ParamValue.integer_value

        message_float = [0.0] * 1
        for i in range(0,1):
            self.current_ParamValue.type = message_dict["signals"][i+2]["value"]["type"]
            self.current_ParamValue.float_value = message_dict["signals"][i+2]["value"]["float_value"]
                        
            message_float[i] = self.current_ParamValue.float_value
        
        message_string = [""] * 3
        for i in range(0,3):
            self.current_ParamValue.type = message_dict["signals"][i+3]["value"]["type"]
            self.current_ParamValue.string_value = message_dict["signals"][i+3]["value"]["string_value"]

            message_string[i] = self.current_ParamValue.string_value

        #message_char = [0] * 1
        #for i in range(0,1):
        #    self.current_ParamValue.type = message_dict["signals"][i+6]["value"]["type"]
        #    self.current_ParamValue.char_value = message_dict["signals"][i+6]["value"]["char_value"]
        
        #    message_char[i] = self.current_ParamValue.char_value

        #message_int_array = [0] * 1
        #for i in range(0,1):
        #    self.current_ParamValue.type = message_dict["signals"][i+5]["value"]["type"]
        #    self.current_ParamValue.char_value = message_dict["signals"][i+5]["value"]["char_value"]

        #    message_char[i] = self.current_ParamValue.char_value

        self.get_logger().info(f"   {message_bool[0]}, \
                                    {message_int[0]}, \
                                    {message_float[0]}, \
                                    {message_string[0]}, {message_string[1]}, {message_string[2]}, \
                                       ") # {chr(message_char[0])}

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