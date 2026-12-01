#!/usr/bin/env python3

from generic_station_controller import StationControllerNode
from flextrix_msgs.msg import Station, SignalDescriptorArray, SignalDescriptor
from flextrix_msgs.action import ActivateStation
from rcl_interfaces.msg import ParameterType, ParameterValue
import rclpy
from rclpy.node import Node
import time
from rclpy.executors import MultiThreadedExecutor

class PCBStationController(StationControllerNode):
    def __init__(self) -> None:
        super().__init__('pcb_station_controller')
        
        self.execution_function = self.pcb_execute_callback
        
        self.is_A = True
        self.servo_integer_value = 90
        
        self.signalDescriptor = SignalDescriptor()
        self.signalDescriptor.value = ParameterValue()
        self.signalDescriptor_array = SignalDescriptorArray()
        self.signalDescriptor_array.signals = [self.signalDescriptor]

    def create_signal_msg(self, name, direction):
            
        pcb_signal = SignalDescriptor()
        pcb_signal.name = name
        pcb_signal.direction = direction
        
        return pcb_signal
    
    def publish_servo_SignalDescriptor_to_cmd(self, name:str, type: int, value) -> None:
            self.signalDescriptor.name = name
            self.signalDescriptor.direction = SignalDescriptor.OUTPUT
            self.signalDescriptor.value.type = type
            self.signalDescriptor.value.integer_value = value
            self.esp_pub.publish(self.signalDescriptor_array)

    def pcb_execute_callback(self, goal_handle):
        
        if self.is_A:
            self.publish_servo_SignalDescriptor_to_cmd(
                "servo_A",
                ParameterType.PARAMETER_INTEGER,
                self.servo_integer_value,
            )   

            time.sleep(1)

            self.publish_servo_SignalDescriptor_to_cmd(
                "servo_A",
                ParameterType.PARAMETER_INTEGER,
                0,
            )
        else:
            self.publish_servo_SignalDescriptor_to_cmd(
                "servo_B",
                ParameterType.PARAMETER_INTEGER,
                self.servo_integer_value,
            )   

            time.sleep(1)

            self.publish_servo_SignalDescriptor_to_cmd(
                "servo_B",
                ParameterType.PARAMETER_INTEGER,
                0,
            )
        
        # Switch sides on the PCB station
        self.is_A = not self.is_A
        
        if self.status.rotation > 0:
            self.status.rotation -= 180
        else:
            self.status.rotation += 180
        self.get_logger().info(f'Flipped phone, new rotation: {self.status.rotation} degrees')
        
def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PCBStationController()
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
