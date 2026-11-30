#!/usr/bin/env python3

from generic_station_controller import StationControllerNode
from flextrix_msgs.msg import Station, SignalDescriptorArray, SignalDescriptor
from flextrix_msgs.action import ActivateStation
from rcl_interfaces.msg import ParameterType, ParameterValue
import rclpy
from rclpy.node import Node
import time
from rclpy.executors import MultiThreadedExecutor



class LaserStationController(StationControllerNode):
    def __init__(self) -> None:
        super().__init__('laser_station_controller')
        
        self.execution_function = self.laser_execute_callback
        
        self.esp_callback_function = self.esp_callback

    def create_signal_msg(self, name, direction):
            
        laser_signal = SignalDescriptor()
        laser_signal.name = name
        laser_signal.direction = direction
        
        return laser_signal

    def laser_execute_callback(self, goal_handle):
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
        
        
def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = LaserStationController()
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
