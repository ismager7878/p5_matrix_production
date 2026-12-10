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
from threading import Lock
import json
import os


class StationControllerNode(Node):
    """
    A generic station controller node that can be used for any station type. Override the "execution_function" to implement the station's specific behavior. EX: self.execution_function = self.laser_execute_callback
    
    Use self.esp_pub.publish(SignalDescriptorArray) to send signals to the ESP
    
    Override the "self.esp_callback_function(msg)" to read signals from the ESP.
    """
    def __init__(self, controller_name: str) -> None:
        """A generic station controller node that can be used for any station type. Override the "execution_function" to implement the station's specific behavior. EX: self.execution_function = self.laser_execute_callback"""
        super().__init__(controller_name)
        # Process types (Station.LASER, Station.MOUNT_BACK_BLACK, ...) this station can do
        self.declare_parameter('supported_operations', Parameter.Type.INTEGER_ARRAY)
        # Remaining stock per process type, capacity_values[i] belongs to capacity_keys[i], -1 is unlimited
        self.declare_parameter('capacity_keys', Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter('capacity_values', Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter('station_id', '')  # Defaults to the last part of the namespace, e.g. 'cover1'
        self.declare_parameter('cycle_time', 1.0)
        self.declare_parameter('position', '0,0')  # [x, y] of the station on the flyway
        self.declare_parameter('rotation', 0)  # Rotation of the station on the flyway, in degrees
        self.declare_parameter('operation_margins', '')  # Margin values for how much space is needed for the stations sequence of local operations(If it has any), and can either be symetric or defined for each side: Ex. "x_marign,y_margin" or "margin_top, margin_right, margin_bottom, margin_left".
        self.declare_parameter('no_go_fence', '')  # Optional permanent no-go area: "x_min,y_min,x_max,y_max" in mm from the bottom-left corner of the station's flyway, in station coordinates (rotates with the station). Empty = none
        self.declare_parameter('required_signals', Parameter.Type.STRING_ARRAY)  # Signals that must be present for the station to be considered IDLE, e.g. ['laser']
        self.declare_parameter('robot_ip', '')  # IP address of the robot, used to connect to the ESP
        self.status = Station()
        
        try:
            self.required_signals = list(self.get_parameter('required_signals').value)
        except ParameterUninitializedException:  # The launch file leaves it out when empty
            self.required_signals = []
        self.status.station_id = self.get_parameter('station_id').value 
        self.robot_ip = self.get_parameter('robot_ip').value
        
        self.config_path = '/home/ws/src/flextrix_stations/config/station_controllers.json'
        
        self.esp_namespace = f'/station_esp/{self.status.station_id}'
        
        self.lock_ = Lock()
        
        self.callback_group = ReentrantCallbackGroup()
        
        self.signal_check = False
        
        self.status_pub = self.create_publisher(Station, 'status', 10)
        self.esp_pub = self.create_publisher(SignalDescriptorArray, f'{self.esp_namespace}/cmd', 10)
        self.esp_sub = self.create_subscription(StationStatus, f'{self.esp_namespace}/status', self.esp_callback, 10, callback_group=self.callback_group)
        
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

        no_go_fence_param = self.get_parameter('no_go_fence')
        if no_go_fence_param.type_ is not Parameter.Type.STRING:
            raise ValueError(f"Parameter 'no_go_fence' must be a string, got {no_go_fence_param.type_}")
        self.status.no_go_fence = no_go_fence_param.value
     
        position = self.get_parameter('position').value

        self.status.position = position
        self.status.rotation = self.get_parameter('rotation').value
        self.status.status = Station.OFFLINE
    
        self.status.operation_margins = self.margin_param.value
        
        self.execution_function = None
        self.esp_callback_function = None  # Optional callback for when the ESP sends a status message, e.g. to read signals and set station status to IDLE when all required signals are present
        
        # The namespace is unique per station, so it makes a readable id that can't collide
        self.status.supported_operations = self.int_list_parameter('supported_operations')
        self.status.rotation = self.get_parameter('rotation').value
    
        self.status.capacity_keys = capacity_keys
        self.status.capacity_values = capacity_values

        
        self.timer = self.create_timer(0.1, self.publish_message, callback_group=self.callback_group)
        self.action_server = ActionServer(
            self,
            ActivateStation,
            'cmd',
            self.execute_callback,
            callback_group=self.callback_group,
        )

    def int_list_parameter(self, name: str) -> list[int]:
        """Value of an integer array parameter, or [] when the launch file leaves it out."""
        try:
            return list(self.get_parameter(name).value)
        except ParameterUninitializedException:
            return []
    
        
    def esp_callback(self, msg: StationStatus) -> None:
        with self.lock_:
            # While a job runs the station is BUSY, but the ESP only reports its own state (IDLE). That must not overwrite
            # BUSY, or the planner sees the station as free mid-job, pushes its xbot off and sends the next one in. The
            # station's own callback still gets these messages: e.g. the cover detection reads the light sensor during a job
            
            if msg.state == StationStatus.IDLE and self.signal_check is False:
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
                self.signal_check = True
                return
            
            if self.status.status == Station.IDLE and msg.state == StationStatus.IDLE:
                self.status.status = Station.BUSY 
                
            if self.esp_callback_function is not None:
                self.esp_callback_function(msg)
                
            if self.status.status == Station.BUSY and msg.state == StationStatus.IDLE:
                self.status.status = Station.IDLE
                return
            
        
    def publish_message(self) -> None:
        self.status_pub.publish(self.status)
        pass

    def load_robot_config(self) -> dict:
        """Load the robot configuration from a JSON file."""
        if not os.path.exists(self.config_path):
            self.get_logger().error(f"Robot config file not found: {self.config_path}")
            return {}
        with open(self.config_path, 'r') as f:
            try:
                config = json.load(f)
                robot_configs = config.get('robot_configs', {})
                self.get_logger().info(f"Robot configs: {robot_configs}")
                self.get_logger().info(f"Example robot config: {robot_configs[0].get('robot_ip')}")
                robot = next((r for r in robot_configs if r.get('robot_ip') == self.robot_ip), None)
                if robot is None:
                    self.get_logger().error(f"No robot config found for IP {self.robot_ip} in {self.config_path}")
                    return {}
                self.get_logger().info(f"Loaded robot config for IP {self.robot_ip} from {self.config_path}")
                return robot
            except json.JSONDecodeError as e:
                self.get_logger().error(f"Error decoding robot config JSON: {e}")
                return {}
        
        
    def execute_callback(self, goal_handle) -> ActivateStation.Result:

        self.status.status = Station.BUSY
        
        feedback = ActivateStation.Feedback()
        feedback.status = ActivateStation.Goal.EXECUTING
        goal_handle.publish_feedback(feedback)
        
        if(self.execution_function is None ):
            self.get_logger().info("No execution function defined, waiting for cycle time")
            time.sleep(self.status.cycle_time)
        else:
            self.get_logger().info("Execution function defined, calling it")
            self.execution_function(goal_handle)
                 
        
        self.status.status = Station.IDLE
        goal_handle.succeed()
        
        result = ActivateStation.Result()
        result.success = True
        result.code = ActivateStation.Goal.SUCCESS
        result.message = 'Processing finished'
        self.get_logger().info(result.message)
        return result

