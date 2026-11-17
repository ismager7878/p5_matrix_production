#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from flextrix_msgs.msg import StationStatus #, ParamValue # , PmcStatus, XbotStatusArray

from rclpy_message_converter import message_converter

from rcl_interfaces.msg import ParameterType

class ReadESP(Node):
    def __init__(self):
        super().__init__("read_esp")

        self.status_subscription = self.create_subscription(
                    StationStatus, "/station_esp/a401326602484881b0a2dae3b7a99bff/return", self.status_callback, 10
        )

        self.mylist = list()

    def status_callback(self, msg):
        self.log_station_status("/station_esp/a401326602484881b0a2dae3b7a99bff/return", msg)

    def log_station_status(self, topic, msg):
        message_dict = message_converter.convert_ros_message_to_dictionary(msg)
        value_fields = {
            ParameterType.PARAMETER_BOOL: "bool_value",
            ParameterType.PARAMETER_INTEGER: "integer_value",
            ParameterType.PARAMETER_DOUBLE: "double_value",
            ParameterType.PARAMETER_STRING: "string_value",
            ParameterType.PARAMETER_BYTE_ARRAY: "byte_array_value",
            ParameterType.PARAMETER_BOOL_ARRAY: "bool_array_value",
            ParameterType.PARAMETER_INTEGER_ARRAY: "integer_array_value",
            ParameterType.PARAMETER_DOUBLE_ARRAY: "double_array_value",
            ParameterType.PARAMETER_STRING_ARRAY: "string_array_value",
        }

        self.mylist.clear()

        for signal in message_dict["signals"]:
            parameter_value = signal["value"]
            parameter_type = parameter_value["type"]

            if parameter_type == ParameterType.PARAMETER_NOT_SET:
                signal_value = None
            else:
                try:
                    value_field = value_fields[parameter_type]
                except KeyError as error:
                    raise ValueError(
                        f"Unsupported parameter type {parameter_type} "
                        f"for signal {signal['name']!r}"
                    ) from error

                if parameter_type == ParameterType.PARAMETER_BYTE_ARRAY:
                    val = [list(parameter_value[value_field][i]) for i in range (len(parameter_value[value_field]))]
                    self.mylist.append(val)
                else:
                    val = parameter_value[value_field]
                    self.mylist.append(val)
                #signal_value = parameter_value[value_field]

            #self.mylist.append(f"Received {topic} signal {signal['name']}: {signal_value}")
            #self.mylist.append(f"{signal_value}")

        self.get_logger().info(f"{self.mylist}")


def main(args=None):
    rclpy.init(args=args)
    node = ReadESP()
    try:
        rclpy.spin_once(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()