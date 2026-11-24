#!/usr/bin/env python3

from collections import deque

import rclpy
from rcl_interfaces.msg import ParameterType, ParameterValue
from rclpy.node import Node

from flextrix_msgs.msg import SignalDescriptor, SignalDescriptorArray, StationStatus
from flextrix_msgs.srv import SendSignalDescriptor


SEND_TOPIC = "/station_esp/a401326602484881b0a2dae3b7a99bff/send_to_esp"
STATUS_TOPIC = "/station_esp/a401326602484881b0a2dae3b7a99bff/receive_from_esp"
SERVICE_TOPIC = "/station_esp/a401326602484881b0a2dae3b7a99bff/call_send_to_esp"

VALUE_FIELDS = {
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


class ESPCommandNode(Node):
    def __init__(self):
        super().__init__("esp_cmd")

        self.publisher = self.create_publisher(SignalDescriptorArray, SEND_TOPIC, 10)
        self.status_subscription = self.create_subscription(
            StationStatus, STATUS_TOPIC, self.status_callback, 10
        )
        self.pending_messages = deque()
        self.retry_timer = None
        self.service = self.create_service(
            SendSignalDescriptor, SERVICE_TOPIC, self.service_callback
        )

    def service_callback(self, request, response):
        try:
            message = self.make_signal_message(request.signal_name, request.value)
        except (KeyError, TypeError, ValueError) as error:
            response.success = False
            response.message = str(error)
            self.get_logger().error(f"Rejected signal request: {error}")
            return response

        self.pending_messages.append(message)
        if self.retry_timer is None:
            self.retry_timer = self.create_timer(1.0, self.publish_pending_command)
            self.publish_pending_command()
        response.success = True
        response.message = "Signal accepted and queued; retrying until StationStatus"
        return response

    def make_signal_message(
        self, signal_name: str, value: ParameterValue
    ) -> SignalDescriptorArray:
        if not signal_name:
            raise ValueError("Set the ROS parameter 'signal_name'")
        if value.type == ParameterType.PARAMETER_NOT_SET:
            raise ValueError("Set a typed ROS parameter named 'value'")

        descriptor = self.make_signal_descriptor(signal_name, value)
        message = SignalDescriptorArray()
        message.signals = [descriptor]
        self.get_logger().info(
            f"Sending signal '{signal_name}' with wire type {descriptor.value.type}"
        )
        return message

    @staticmethod
    def make_signal_descriptor(
        signal_name: str, value: ParameterValue
    ) -> SignalDescriptor:
        if value.type not in VALUE_FIELDS:
            raise ValueError(
                f"Unsupported ROS parameter type code: {value.type}"
            )

        descriptor_value = value
        if value.type == ParameterType.PARAMETER_BYTE_ARRAY:
            if value.byte_array_value and value.integer_array_value:
                raise ValueError(
                    "Set either byte_array_value or integer_array_value for a byte array"
                )
            if value.integer_array_value:
                byte_values = []
                for item in value.integer_array_value:
                    if not 0 <= item <= 255:
                        raise ValueError(
                            "Byte array values must be in the range [0, 255]"
                        )
                    byte_values.append(bytes((item,)))

                descriptor_value = ParameterValue()
                descriptor_value.type = ParameterType.PARAMETER_BYTE_ARRAY
                descriptor_value.byte_array_value = byte_values

        descriptor = SignalDescriptor()
        descriptor.name = signal_name
        descriptor.direction = SignalDescriptor.OUTPUT
        descriptor.value = descriptor_value
        return descriptor

    def publish_pending_command(self):
        if self.pending_messages:
            self.publisher.publish(self.pending_messages[0])
            self.get_logger().info(
                "Published command; waiting for a StationStatus message"
            )

    def status_callback(self, msg: StationStatus):
        if self.pending_messages:
            self.pending_messages.popleft()
            if self.pending_messages:
                self.publish_pending_command()
            elif self.retry_timer is not None:
                self.retry_timer.cancel()
                self.retry_timer = None
            self.get_logger().info(
                f"Received StationStatus from {msg.station_identifier!r}; "
                "advancing the signal queue"
            )


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ESPCommandNode()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
