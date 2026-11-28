#!/usr/bin/env python3

import json
import time

import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.exceptions import ParameterUninitializedException
from rclpy.node import Node
from rclpy.parameter import Parameter
from flextrix_msgs.msg import Station, SignalDescriptor, SignalDescriptorArray
from flextrix_msgs.action import ActivateStation

from rcl_interfaces.msg import ParameterType, ParameterValue

class PythonNode(Node):
    """Fake station that publishes its status and simulates processing."""

    def __init__(self) -> None:
        super().__init__('test_station')
        # Process types (Station.LASER, Station.MOUNT_BACK_BLACK, ...) this station can do
        self.declare_parameter('supported_operations', Parameter.Type.INTEGER_ARRAY)
        # Remaining stock per process type, capacity_values[i] belongs to capacity_keys[i], -1 is unlimited
        self.declare_parameter('capacity_keys', Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter('capacity_values', Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter('station_id', '')  # Defaults to the last part of the namespace, e.g. 'cover1'
        self.declare_parameter('cycle_time', 1.0)
        self.declare_parameter('position', [0, 0])  # [x, y] of the station on the flyway
        self.declare_parameter('rotation', 0)  # Rotation of the station on the flyway, in degrees
        self.declare_parameter('operation_margins', '')  # Margin values for how much space is needed for the stations sequence of local operations(If it has any), and can either be symetric or defined for each side: Ex. "x_marign,y_margin" or "margin_top, margin_right, margin_bottom, margin_left".

        self.status_pub = self.create_publisher(Station, 'status', 10)
        self.signalDescriptor_pub = self.create_publisher(
            SignalDescriptorArray,
            '/station_esp/a401326602484881b0a2dae3b7a99bff/cmd',
            10,
        )

        self.status = Station()
        self.status.cycle_time = self.get_parameter('cycle_time').value

        self.signalDescriptor = SignalDescriptor()
        self.signalDescriptor.value = ParameterValue()
        self.signalDescriptor_array = SignalDescriptorArray()
        self.signalDescriptor_array.signals = [self.signalDescriptor]

        # Published as "x,y", the format the planner's parse_position expects
        position = self.get_parameter('position').value
        if len(position) != 2:
            raise ValueError(f"Parameter 'position' must be [x, y], got {list(position)}")
        self.status.position = f"{position[0]},{position[1]}"
        self.status.rotation = self.get_parameter('rotation').value
        self.status.status = Station.IDLE
        
        self.margin_param = self.get_parameter('operation_margins')
        if self.margin_param.type_ == Parameter.Type.STRING:
            self.status.operation_margins = self.margin_param.value
        
        # The namespace is unique per station, so it makes a readable id that can't collide
        self.status.station_id = self.get_parameter('station_id').value or self.get_namespace().rstrip('/').split('/')[-1]

        self.status.supported_operations = self.int_list_parameter('supported_operations')
        
        self.status.rotation = self.get_parameter('rotation').value

        capacity_keys = self.int_list_parameter('capacity_keys')
        capacity_values = self.int_list_parameter('capacity_values')
        if len(capacity_keys) != len(capacity_values):
            raise ValueError(f"Parameters 'capacity_keys' and 'capacity_values' must have the same length, got {len(capacity_keys)} and {len(capacity_values)}")
        self.status.capacity_keys = capacity_keys
        self.status.capacity_values = capacity_values
        
        callback_group = ReentrantCallbackGroup()
        self.timer = self.create_timer(0.1, self.publish_message, callback_group=callback_group)
        self.action_server = ActionServer(
            self,
            ActivateStation,
            'cmd',
            self.execute_callback,
            callback_group=callback_group,
        )

    def int_list_parameter(self, name: str) -> list[int]:
        """Value of an integer array parameter, or [] when the launch file leaves it out."""
        try:
            return list(self.get_parameter(name).value)
        except ParameterUninitializedException:
            return []

    def publish_message(self) -> None:
        self.status_pub.publish(self.status)
        pass
    
    def publish_servo_SignalDescriptor_to_cmd(self, name:str, type: int, value: any) -> None:
        self.signalDescriptor.name = name
        self.signalDescriptor.direction = SignalDescriptor.OUTPUT
        self.signalDescriptor.value.type = type
        self.signalDescriptor.value.integer_value = value
        self.signalDescriptor_pub.publish(self.signalDescriptor_array)

    def action_parameters(self, parameters: str) -> tuple[str, int]:
        try:
            values = json.loads(parameters)
        except json.JSONDecodeError as error:
            raise ValueError("Action parameters must be a JSON object") from error

        if not isinstance(values, dict):
            raise ValueError("Action parameters must be a JSON object")

        dispensing_side = values.get("dispensing_side")
        if dispensing_side not in ("A", "B"):
            raise ValueError("'dispensing_side' must be either 'A' or 'B'")

        integer_value = values.get("integer_value")
        if isinstance(integer_value, bool) or not isinstance(integer_value, int):
            raise ValueError("'integer_value' must be an integer")
        if not 0 <= integer_value <= 180:
            raise ValueError("'integer_value' must be between 0 and 180")
        return dispensing_side, integer_value

    def execute_callback(self, goal_handle) -> ActivateStation.Result:
        """Fake the processing by waiting the cycle time, then succeed."""
        try:
            dispensing_side, integer_value = self.action_parameters(
                goal_handle.request.parameters
            )
        except ValueError as error:
            self.get_logger().error(str(error))
            goal_handle.abort()
            result = ActivateStation.Result()
            result.success = False
            result.code = ActivateStation.Goal.FAILURE
            result.message = str(error)
            return result

        cycle_time = self.status.cycle_time
        self.get_logger().info(f'Processing started, waiting {cycle_time:.2f}s')

        self.status.status = Station.BUSY
        
        feedback = ActivateStation.Feedback()
        feedback.status = ActivateStation.Goal.EXECUTING
        goal_handle.publish_feedback(feedback)

        self.publish_servo_SignalDescriptor_to_cmd(
            f"servo_{dispensing_side}",
            ParameterType.PARAMETER_INTEGER,
            integer_value,
        )

        time.sleep(cycle_time)

        self.publish_servo_SignalDescriptor_to_cmd(
            f"servo_{dispensing_side}",
            ParameterType.PARAMETER_INTEGER,
            0,
        )
        

        self.status.status = Station.IDLE
        goal_handle.succeed()
        
        if Station.MOUNT_PCB in self.status.supported_operations:
            if self.status.rotation > 0:
                self.status.rotation -= 180
            else:
                self.status.rotation += 180
            self.get_logger().info(f'Flipped phone, new rotation: {self.status.rotation} degrees')

        result = ActivateStation.Result()
        result.success = True
        result.code = ActivateStation.Goal.SUCCESS
        result.message = 'Processing finished'
        self.get_logger().info(result.message)
        return result


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PythonNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
