#!/usr/bin/env python3

from enum import EJECT

from generic_station_controller import StationControllerNode
from flextrix_msgs.msg import Station, SignalDescriptorArray, SignalDescriptor
from flextrix_msgs.action import ActivateStation
from rcl_interfaces.msg import ParameterType, ParameterValue
import rclpy
from rclpy.node import Node
import time
from rclpy.executors import MultiThreadedExecutor

IDLE_POS = 40
LOAD_AND_PUSH_POS = -5
EJECT_POS = 85

Fuse_in_turner = 1000
Fuse_out_turner = 1800



class FuseStationController(StationControllerNode):
    def __init__(self) -> None:
        super().__init__('fuse_station_controller')
        
        self.execution_function = self.fuse_execute_callback
        
        self.set_gripper_position(IDLE_POS)
        
    def create_signal_msg(self, name, direction):
                
            signal = SignalDescriptor()
            signal.name = name
            signal.direction = direction
            
            return signal

    def set_gripper_position(self, position: int) -> None:
        # Publish the gripper position to the ESP
        signal_msg = self.create_signal_msg('servo', SignalDescriptor.INPUT)
        signal_msg.value.integer_value = position
        signal_msg.value.type = ParameterType.PARAMETER_INTEGER
        signal_array_msg = SignalDescriptorArray()
        signal_array_msg.signals = [signal_msg]
        self.esp_pub.publish(signal_array_msg)


    def fuse_execute_callback(self, goal_handle):
        
        self.set_gripper_position(LOAD_AND_PUSH_POS)
        time.sleep(Fuse_in_turner / 1000)
        self.set_gripper_position(EJECT_POS)
        time.sleep(Fuse_out_turner / 1000)
        self.set_gripper_position(LOAD_AND_PUSH_POS)
        time.sleep(Fuse_in_turner / 1000)
        self.set_gripper_position(IDLE_POS)
        
        
def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = FuseStationController()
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
