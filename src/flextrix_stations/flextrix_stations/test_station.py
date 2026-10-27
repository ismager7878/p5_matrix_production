#!/usr/bin/env python3

import time

import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from flextrix_msgs.msg import Station
from flextrix_msgs.action import ActivateStation

class PythonNode(Node):
    """Fake station that publishes its status and simulates processing."""

    def __init__(self) -> None:
        super().__init__('test_station')
        self.declare_parameter('mount_back', False)
        self.declare_parameter('mount_front', False)
        self.declare_parameter('laser', False)
        self.declare_parameter('unload_phone', False)
        self.declare_parameter('inspection', False)
        self.declare_parameter('mount_pcb', False)
        self.declare_parameter('mount_fuse', False)
        self.declare_parameter('cycle_time', 1.0)

        self.status_pub = self.create_publisher(Station, 'status', 10)

        self.status = Station()
        self.status.cycle_time = self.get_parameter('cycle_time').value
        self.status.status = 0
        self.status.online = True
        self.status.mount_back = self.get_parameter('mount_back').value
        self.status.mount_front = self.get_parameter('mount_front').value
        self.status.laser = self.get_parameter('laser').value
        self.status.unload_phone = self.get_parameter('unload_phone').value
        self.status.inspection = self.get_parameter('inspection').value
        self.status.mount_pcb = self.get_parameter('mount_pcb').value
        self.status.mount_fuse = self.get_parameter('mount_fuse').value

        # Reentrant group + multithreaded executor so the status timer keeps
        # publishing while a goal is sleeping through its cycle time
        callback_group = ReentrantCallbackGroup()
        self.timer = self.create_timer(1.0, self.publish_message, callback_group=callback_group)
        self.action_server = ActionServer(
            self,
            ActivateStation,
            'cmd',
            self.execute_callback,
            callback_group=callback_group,
        )

    def publish_message(self) -> None:
        self.status_pub.publish(self.status)

    def execute_callback(self, goal_handle) -> ActivateStation.Result:
        """Fake the processing by waiting the cycle time, then succeed."""
        cycle_time = self.status.cycle_time
        self.get_logger().info(f'Processing started, waiting {cycle_time:.2f}s')

        self.status.status = ActivateStation.Goal.EXECUTING
        feedback = ActivateStation.Feedback()
        feedback.status = ActivateStation.Goal.EXECUTING
        goal_handle.publish_feedback(feedback)

        time.sleep(cycle_time)

        self.status.status = 0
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
