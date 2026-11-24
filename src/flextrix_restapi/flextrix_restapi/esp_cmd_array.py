#!/usr/bin/env python3

import rclpy
from rcl_interfaces.msg import ParameterType, ParameterValue
from rclpy.node import Node
from rclpy.parameter import Parameter

from flextrix_msgs.msg import SignalDescriptor, SignalDescriptorArray, StationStatus
from flextrix_msgs.srv import SendSignalDescriptors


SEND_TOPIC = "/station_esp/a401326602484881b0a2dae3b7a99bff/send_to_esp"
STATUS_TOPIC = "/station_esp/a401326602484881b0a2dae3b7a99bff/receive_from_esp"
SERVICE_TOPIC = "/station_esp/a401326602484881b0a2dae3b7a99bff/call_send_to_esp_array"

VALUE_TYPES = {
    ParameterType.PARAMETER_BOOL: Parameter.Type.BOOL,
    ParameterType.PARAMETER_INTEGER: Parameter.Type.INTEGER,
    ParameterType.PARAMETER_DOUBLE: Parameter.Type.DOUBLE,
    ParameterType.PARAMETER_STRING: Parameter.Type.STRING,
}
VALUE_TYPE_CODES = {
    parameter_type: value_type for value_type, parameter_type in VALUE_TYPES.items()
}


class ESPCommandArrayNode(Node):
    def __init__(self):
        super().__init__("esp_cmd_array")

        self.publisher = self.create_publisher(SignalDescriptorArray, SEND_TOPIC, 10)
        self.status_subscription = self.create_subscription(
            StationStatus, STATUS_TOPIC, self.status_callback, 10
        )

        self.pending_messages = []
        self.retry_timer = None
        self.service = self.create_service(
            SendSignalDescriptors, SERVICE_TOPIC, self.service_callback
        )

    def service_callback(self, request, response):
        try:
            values = self.parameter_from_value(request.values)
            message = self.make_signal_message(
                request.signal_names, values, request.value_types
            )
        except (KeyError, TypeError, ValueError) as error:
            response.success = False
            response.message = str(error)
            self.get_logger().error(f"Rejected signal-array request: {error}")
            return response

        self.pending_messages.append(message)
        if self.retry_timer is None:
            self.retry_timer = self.create_timer(1.0, self.publish_pending_command)
            self.publish_pending_command()
        response.success = True
        response.message = (
            "Signals accepted and queued; retrying until StationStatus"
        )
        return response

    @staticmethod
    def parameter_from_value(value: ParameterValue) -> Parameter:
        parameter_types = {
            ParameterType.PARAMETER_BOOL: Parameter.Type.BOOL,
            ParameterType.PARAMETER_INTEGER: Parameter.Type.INTEGER,
            ParameterType.PARAMETER_DOUBLE: Parameter.Type.DOUBLE,
            ParameterType.PARAMETER_STRING: Parameter.Type.STRING,
            ParameterType.PARAMETER_BYTE_ARRAY: Parameter.Type.BYTE_ARRAY,
            ParameterType.PARAMETER_BOOL_ARRAY: Parameter.Type.BOOL_ARRAY,
            ParameterType.PARAMETER_INTEGER_ARRAY: Parameter.Type.INTEGER_ARRAY,
            ParameterType.PARAMETER_DOUBLE_ARRAY: Parameter.Type.DOUBLE_ARRAY,
            ParameterType.PARAMETER_STRING_ARRAY: Parameter.Type.STRING_ARRAY,
        }
        try:
            parameter_type = parameter_types[value.type]
        except KeyError as error:
            raise ValueError(
                f"Unsupported ROS parameter type code: {value.type}"
            ) from error

        parameter_value = {
            ParameterType.PARAMETER_BOOL: value.bool_value,
            ParameterType.PARAMETER_INTEGER: value.integer_value,
            ParameterType.PARAMETER_DOUBLE: value.double_value,
            ParameterType.PARAMETER_STRING: value.string_value,
            ParameterType.PARAMETER_BYTE_ARRAY: bytes(value.byte_array_value),
            ParameterType.PARAMETER_BOOL_ARRAY: list(value.bool_array_value),
            ParameterType.PARAMETER_INTEGER_ARRAY: list(value.integer_array_value),
            ParameterType.PARAMETER_DOUBLE_ARRAY: list(value.double_array_value),
            ParameterType.PARAMETER_STRING_ARRAY: list(value.string_array_value),
        }[value.type]
        return Parameter("values", type_=parameter_type, value=parameter_value)

    def make_signal_message(
        self, signal_names: list[str], values: Parameter, value_types: list[int]
    ) -> SignalDescriptorArray:
        if values.type_ not in (
            Parameter.Type.BOOL_ARRAY,
            Parameter.Type.BYTE_ARRAY,
            Parameter.Type.INTEGER_ARRAY,
            Parameter.Type.DOUBLE_ARRAY,
            Parameter.Type.STRING_ARRAY,
        ):
            raise ValueError(
                "'values' must be a bool, integer, double, or string array"
            )

        names = signal_names
        items = values.value
        if not names or len(names) != len(items):
            raise ValueError(
                "'signal_names' and 'values' must have the same non-zero length"
            )
        if any(not name for name in names):
            raise ValueError("'signal_names' cannot contain empty names")

        if not value_types:
            types = [ParameterType.PARAMETER_NOT_SET] * len(names)
        elif len(value_types) != len(names):
            raise ValueError(
                "'value_types' must match the length of 'signal_names'"
            )
        elif any(type(value_type) is not int for value_type in value_types):
            raise ValueError("'value_types' must contain integer type codes")
        else:
            types = value_types

        scalar_type = {
            Parameter.Type.BOOL_ARRAY: Parameter.Type.BOOL,
            Parameter.Type.BYTE_ARRAY: Parameter.Type.INTEGER,
            Parameter.Type.INTEGER_ARRAY: Parameter.Type.INTEGER,
            Parameter.Type.DOUBLE_ARRAY: Parameter.Type.DOUBLE,
            Parameter.Type.STRING_ARRAY: Parameter.Type.STRING,
        }[values.type_]
        descriptors = []
        for name, item, value_type in zip(names, items, types):
            parameter = Parameter("value", type_=scalar_type, value=item)
            descriptors.append(self.make_signal_descriptor(name, parameter, value_type))

        message = SignalDescriptorArray()
        message.signals = descriptors
        self.get_logger().info(f"Sending {len(descriptors)} signal(s)")
        return message

    @staticmethod
    def make_signal_descriptor(
        signal_name: str, parameter: Parameter, value_type: int = 0
    ) -> SignalDescriptor:
        parameter_type = parameter.type_
        parameter_value = parameter.value

        if value_type == ParameterType.PARAMETER_NOT_SET:
            value_type = VALUE_TYPE_CODES[parameter_type]
        elif value_type not in VALUE_TYPES:
            raise ValueError(
                f"Unsupported scalar value_type {value_type}; "
                "expected a type code from 1 to 4"
            )
        elif parameter_type != VALUE_TYPES[value_type]:
            raise ValueError(
                f"value_type {value_type} does not match ROS parameter type "
                f"{parameter_type.name}"
            )

        value = ParameterValue()
        value.type = value_type
        if value_type == ParameterType.PARAMETER_BOOL:
            value.bool_value = parameter_value
        elif value_type == ParameterType.PARAMETER_INTEGER:
            if not -(2**63) <= parameter_value < 2**63:
                raise ValueError("Integer signal values must fit in signed int64")
            value.integer_value = parameter_value
        elif value_type == ParameterType.PARAMETER_DOUBLE:
            value.double_value = parameter_value
        elif value_type == ParameterType.PARAMETER_STRING:
            value.string_value = parameter_value

        descriptor = SignalDescriptor()
        descriptor.name = signal_name
        descriptor.direction = SignalDescriptor.OUTPUT
        descriptor.value = value
        return descriptor

    def publish_pending_command(self):
        if self.pending_messages:
            self.publisher.publish(self.pending_messages[0])
            self.get_logger().info(
                "Published command; waiting for a StationStatus message"
            )

    def status_callback(self, msg: StationStatus):
        if self.pending_messages:
            self.pending_messages.pop(0)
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
        node = ESPCommandArrayNode()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
