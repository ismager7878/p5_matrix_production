#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from flextrix_msgs.srv import SendSignalDescriptor
from rcl_interfaces.msg import ParameterType, ParameterValue
import time

SERVICE_TOPIC = "/station_esp/a401326602484881b0a2dae3b7a99bff/call_send_to_esp"

class PCBDispenserNode(Node):
    def __init__(self):
        super().__init__("pcb_dispenser_node")

        self.declare_parameter("dispensing_side", "")
        self.dispensing_side = self.get_parameter("dispensing_side").value

        if self.dispensing_side not in ("A", "B"):
            raise ValueError("Please use dispensing_side parameter value \"A\" or \"B\"")

        self.client = self.create_client(
            SendSignalDescriptor,
            SERVICE_TOPIC,
        )

        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Service not available, waiting...")

        call_started = time.perf_counter()
        self.send_position(110)
        time.sleep(1) # 1 second delay
        self.send_position(0)
        time.sleep(1) # 1 second delay

        self.get_logger().info(f"Execution time: {time.perf_counter() - call_started}")

    def send_position(self, position):
        request = SendSignalDescriptor.Request()
        request.signal_name = f"servo_{self.dispensing_side}_pos"
        request.value = ParameterValue()
        request.value.type = ParameterType.PARAMETER_INTEGER
        request.value.integer_value = position

        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        response = future.result()
        if response is None:
            raise RuntimeError("Signal service call completed without a response")
        if not response.success:
            raise RuntimeError(f"Signal request rejected: {response.message}")
        self.get_logger().info(f"Signal request accepted: {response.message}")

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PCBDispenserNode()
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
