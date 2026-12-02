#!/usr/bin/env python3

from build.flextrix_msgs.ament_cmake_python.flextrix_msgs.flextrix_msgs.msg._station_status import StationStatus
from generic_station_controller import StationControllerNode
from flextrix_msgs.msg import Station, SignalDescriptorArray, SignalDescriptor
from flextrix_msgs.action import ActivateStation
from rcl_interfaces.msg import ParameterType, ParameterValue
import rclpy
from rclpy.node import Node
import time
import json
from rclpy.executors import MultiThreadedExecutor




class LoadUnloadStationController(StationControllerNode):
    def __init__(self) -> None:
        super().__init__('loading_unload_station_controller')
        
        self.execution_function = self.laser_execute_callback
        self.esp_callback_function = self.esp_read
        
        
    def esp_read(self, msg: StationStatus) -> None:
        signals = msg.signals
        light_value = next(s.value.interger_value for s in signals if s.name == "light_1")
        self.get_logger(f"Value: {light_value}")

        self.status.

        pass

    def laser_execute_callback(self, goal_handle):

        params = json.load(goal_handle.request.parameters, None)

        if params is None:
            return 

        goal_index = int(params["operation_index"])
        self.get_logger(f"Goal: {goal_index}")
        
        
        pass
        
def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = LoadUnloadStationController()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
