#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from flextrix_msgs.srv import SendSignalDescriptor
from rcl_interfaces.msg import ParameterType, ParameterValue
import time
from flextrix_msgs.msg import SignalDescriptor, SignalDescriptorArray

CMD_TOPIC = "/station_esp/a401326602484881b0a2dae3b7a99bff/cmd"

class PCBDispenserNode_dispenseB(Node):
    def __init__(self):
        super().__init__("pcb_station_dispense_B")

        self.signalDescriptor_pub = self.create_publisher(
            SignalDescriptorArray,
            CMD_TOPIC,
            10
        )

        call_started = time.perf_counter()
        time.sleep(1)
        self.send_position(90)
        time.sleep(1) # 1 second delay
        self.send_position(0)

        self.get_logger().info(f"Execution time: {time.perf_counter() - call_started}")

    def send_position(self, position):
        request = SignalDescriptorArray()
        signal = SignalDescriptor()
        signal.name = "servo_B"
        signal.value = ParameterValue()
        signal.value.type = ParameterType.PARAMETER_INTEGER
        signal.value.integer_value = position
        request.signals = [signal]
        self.signalDescriptor_pub.publish(request)

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PCBDispenserNode_dispenseB()
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
