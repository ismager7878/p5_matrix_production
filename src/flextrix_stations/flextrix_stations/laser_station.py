#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

class LaserStation(Node):

    def __init__(self) -> None:
        super().__init__('laser_station')
        self.timer = self.create_timer(1.0, self.publish_message)



def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = LaserStation()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
