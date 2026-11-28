#!/usr/bin/env python3

import re
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node

# An ESP station shows up as /station_esp/<32 hex uuid>/status once it connects to the bridge
ESP_STATUS_TOPIC = re.compile(r'^/station_esp/([0-9a-f]{32})/status$')


class StationManager(Node):
    """Starts a station launch file for every ESP station that connects to ROS."""

    def __init__(self) -> None:
        super().__init__('station_manager')
        self.declare_parameter('launch_package', 'flextrix_stations')
        self.declare_parameter('launch_file', 'laser_station_launch.py')
        # Seconds to wait before relaunching a station whose launch exited (crashed, or no config for its uuid)
        self.declare_parameter('restart_delay', 10.0)

        self.launch_package = self.get_parameter('launch_package').value
        self.launch_file = self.get_parameter('launch_file').value
        self.restart_delay = self.get_parameter('restart_delay').value

        self.stations: dict[str, subprocess.Popen] = {}  # station uuid -> running `ros2 launch` process
        self.last_spawn: dict[str, float] = {}  # station uuid -> time of the last launch attempt

        self.timer = self.create_timer(1.0, self.discover_stations)

    def discover_stations(self) -> None:
        for topic_name, _ in self.get_topic_names_and_types():
            match = ESP_STATUS_TOPIC.match(topic_name)
            if not match:
                continue

            # The station node's own subscription keeps the topic listed after the ESP leaves,
            # but the bridge only has a publisher on it while the ESP is connected
            if self.count_publishers(topic_name) == 0:
                continue

            station_uuid = match.group(1)
            process = self.stations.get(station_uuid)
            if process is not None and process.poll() is None:
                continue  # Already running

            if time.monotonic() - self.last_spawn.get(station_uuid, float('-inf')) < self.restart_delay:
                continue

            if process is not None:
                self.get_logger().warn(f'Launch for station {station_uuid} exited with code {process.returncode}, relaunching')
            self.spawn_station_node(station_uuid)

    def spawn_station_node(self, station_uuid: str) -> None:
        cmd = ['ros2', 'launch', self.launch_package, self.launch_file, f'station_id:={station_uuid}']
        self.get_logger().info(f'Launching station {station_uuid}: {" ".join(cmd)}')
        self.last_spawn[station_uuid] = time.monotonic()
        self.stations[station_uuid] = subprocess.Popen(cmd)

    def stop_stations(self) -> None:
        """SIGINT every launch so it shuts its nodes down cleanly, then kill whatever is left."""
        running = [p for p in self.stations.values() if p.poll() is None]
        for process in running:
            process.send_signal(signal.SIGINT)
        for process in running:
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()
        self.stations.clear()

    def destroy_node(self) -> None:
        self.stop_stations()
        super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = StationManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
