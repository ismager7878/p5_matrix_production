#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from unique_identifier_msgs.msg import UUID

class StationManager(Node):

    def __init__(self) -> None:
        super().__init__('station_manager')
        self.topic_list = []
        self.timer = self.create_timer(1.0, self.get_stations)

    def get_stations(self) -> None:
        self.topic_list = self.get_topic_names_and_types()

        for topic_name, topic_types in self.topic_list:
            types_str = ", ".join(topic_types)
            self.get_logger().info(f"Topic: {topic_name} | Type: {types_str}")
    
    def spawn_station_node(self, station_uuid: UUID, station_name: str, ) -> None:
        if station_type == "laser_station":
            self.get_logger().info("Launching Laser Station Node...")
            # Here you would add the logic to launch the laser station node
        else:
            self.get_logger().warn(f"Unknown node type: {station_type}")



def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = StationManager()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
