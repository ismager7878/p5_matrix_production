#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from flextrix_stations.robot_station import RobotStation


class RobotStation(Node):

    def __init__(self) -> None:
        super().__init__('robot_station')
        self.publisher = self.create_publisher(String, 'laser_chatter', 10)
        self.timer = self.create_timer(1.0, self.publish_message)
        self.robot_station = RobotStation()

    def publish_message(self) -> None:
        message = String()
        message.data = 'Hello from Python'
        self.publisher.publish(message)
        self.get_logger().info(message.data)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PythonNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
