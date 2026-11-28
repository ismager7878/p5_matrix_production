#!/usr/bin/env python3

import time

import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.exceptions import ParameterUninitializedException
from rclpy.node import Node
from rclpy.parameter import Parameter
from flextrix_msgs.msg import Station, StationStatus, SignalDescriptor, SignalDescriptorArray
from flextrix_msgs.action import ActivateStation
from rcl_interfaces.msg import ParameterType, ParameterValue

class PythonNode(Node):
    
    def __init__(self) -> None:
        super().__init__('laser_station')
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
        
        self.status = Station()
        self.required_signals = ['laser']
        
        self.status.station_id = self.get_parameter('station_id').value 
        
        self.esp_namespace = f'/station_esp/{self.status.station_id}'
        
        self.status_pub = self.create_publisher(Station, 'status', 10)
        self.esp_pub = self.create_publisher(SignalDescriptorArray, f'{self.esp_namespace}/cmd', 10)
        self.esp_sub = self.create_subscription(StationStatus, f'{self.esp_namespace}/status', self.esp_callback, 10)
        
        self.write_signals = []
        self.read_signals = []
        
        self.status.cycle_time = self.get_parameter('cycle_time').value
        
        capacity_keys = self.int_list_parameter('capacity_keys')
        capacity_values = self.int_list_parameter('capacity_values')
        if len(capacity_keys) != len(capacity_values):
            raise ValueError(f"Parameters 'capacity_keys' and 'capacity_values' must have the same length, got {len(capacity_keys)} and {len(capacity_values)}")

        self.margin_param = self.get_parameter('operation_margins')
        if self.margin_param.type_ is not Parameter.Type.STRING:
            raise ValueError(f"Parameter 'operation_margins' must be a string, got {self.margin_param.type_}")
     
        position = self.get_parameter('position').value
        if len(position) != 2:
            raise ValueError(f"Parameter 'position' must be [x, y], got {list(position)}")
        
        self.status.position = f"{position[0]},{position[1]}"
        self.status.rotation = self.get_parameter('rotation').value
        self.status.status = Station.OFFLINE
    
        self.status.operation_margins = self.margin_param.value
        
        # The namespace is unique per station, so it makes a readable id that can't collide
        self.status.supported_operations = self.int_list_parameter('supported_operations')
        self.status.rotation = self.get_parameter('rotation').value
    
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
    
        
    def esp_callback(self, msg: StationStatus) -> None:
        if msg.state == self.status.status:
            return
        
        if msg.state == StationStatus.IDLE:
            signal_names = [signal.name for signal in msg.signals]
            if all(signal in signal_names for signal in self.required_signals):
                self.get_logger().info("All required signals are present, setting station to IDLE")
                self.status.status = Station.IDLE
                
                self.write_signals = [signal for signal in msg.signals if signal.direction == SignalDescriptor.OUTPUT or signal.direction == SignalDescriptor.INOUT]
                self.read_signals = [signal for signal in msg.signals if signal.direction == SignalDescriptor.INPUT or signal.direction == SignalDescriptor.INOUT]
            else:
                self.get_logger().info("Not all required signals are present, setting station to OFFLINE")
                self.status.status = Station.OFFLINE
                return
        
        if msg.state is not StationStatus.IDLE and msg.state is not StationStatus.BUSY:
            self.get_logger().info(f"Received unknown state {msg.state}, setting station to OFFLINE")
            self.status.status = Station.OFFLINE
            return
        
    def publish_message(self) -> None:
        self.status_pub.publish(self.status)
        pass

    def create_signal_msg(self, name, direction):
            
        laser_signal = SignalDescriptor()

        laser_signal.name = name
        laser_signal.direction = direction
        
        return laser_signal
        
    def execute_callback(self, goal_handle) -> ActivateStation.Result:
        """Fake the processing by waiting the cycle time, then succeed."""
        cycle_time = self.status.cycle_time
        self.get_logger().info(f'Processing started, waiting {cycle_time:.2f}s')

        self.status.status = Station.BUSY
        
        feedback = ActivateStation.Feedback()
        feedback.status = ActivateStation.Goal.EXECUTING
        goal_handle.publish_feedback(feedback)

        signal_array_msg = SignalDescriptorArray()

        laser_signal = self.create_signal_msg("laser", SignalDescriptor.INPUT)

        value = ParameterValue()
        value.bool_value = True
        value.type = ParameterType.PARAMETER_BOOL
        
        laser_signal.value = value
        
        signal_array_msg.signals = [laser_signal]
        
        self.esp_pub.publish(signal_array_msg)
        
        time.sleep(1)
        
        laser_signal.value.bool_value = False
        
        signal_array_msg.signals = [laser_signal]
        
        self.esp_pub.publish(signal_array_msg)        
        
        self.status.status = Station.IDLE
        goal_handle.succeed()
        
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
