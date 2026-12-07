#!/usr/bin/env python3

import json
import os
import re
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.subscription import Subscription
from flextrix_msgs.msg import Station, StationStatus, SignalDescriptor, SignalDescriptorArray
from rclpy.executors import MultiThreadedExecutor
from rcl_interfaces.msg import ParameterType, ParameterValue
from rclpy.callback_groups import ReentrantCallbackGroup
# An ESP station shows up as /station_esp/<32 hex uuid>/status once it connects to the bridge
ESP_STATUS_TOPIC = re.compile(r'^/station_esp/([0-9a-f]{32})/status$')


class StationManager(Node):
    """Starts a station launch file for every ESP station that connects to ROS."""

    def __init__(self) -> None:
        super().__init__('station_manager')
        self.declare_parameter('launch_package', 'flextrix_stations')
        self.declare_parameter('launch_file', 'station_controller_launch.py')
        self.declare_parameter('station_controllers_file', 'src/flextrix_stations/config/station_controllers.json')
        
        # Seconds to wait before relaunching a station whose launch exited (crashed, or no config for its uuid)
        self.declare_parameter('restart_delay', 5.0)
        self.declare_parameter('station_lifetime', 5.0)  # Seconds to wait before killing a station whose ESP has disconnected
    
        self.launch_package = self.get_parameter('launch_package').value
        self.launch_file = self.get_parameter('launch_file').value
        self.restart_delay = self.get_parameter('restart_delay').value
        
        
        self.namespaces: dict[str, str] = {}  # station uuid -> namespace used for its launch
        
        self.station_subs: dict[str, Subscription] = {}  # station uuid -> subscription to its ESP status topic

        self.stations: dict[str, subprocess.Popen] = {}  # station uuid -> running `ros2 launch` process
        self.last_spawn: dict[str, float] = {}  # station uuid -> time of the last launch attempt
        self.last_status_message: dict[str, float] = {}  # station uuid -> time of the last status message received
        
        self.supported_station_controllers = self.load_supported_station_controllers()

        self.timer = self.create_timer(1.0, self.discover_stations)

    def load_supported_station_controllers(self):
        """Load the station controllers from the JSON file."""
        controllers_file = self.get_parameter('station_controllers_file').value
        try:
            with open(controllers_file) as f:
                data = json.load(f)
                return data.get('controllers', {})
        except Exception as e:
            self.get_logger().error(f"Failed to load station controllers from {controllers_file}: {e}")
            return {}

    def station_status_callback(self, msg: StationStatus) -> None:
        station_uuid = msg.station_identifier
        self.last_status_message[station_uuid] = time.monotonic()
        
        process = self.stations.get(station_uuid)
        if process is not None and process.poll() is None:
            return
        
        if time.monotonic() - self.last_spawn.get(station_uuid, float('-inf')) < self.restart_delay:
            return

        if process is not None:
            self.get_logger().warn(f'Launch for station {station_uuid} exited with code {process.returncode}, relaunching')
            
        self.spawn_station_node(msg)
        
    def discover_stations(self) -> None:
        
        for topic_name, _ in self.get_topic_names_and_types():
            match = ESP_STATUS_TOPIC.match(topic_name)
            if not match:
                continue

            # The station node's own subscription keeps the topic listed after the ESP leaves,
            # but the bridge only has a publisher on it while the ESP is connected
            if self.count_publishers(topic_name) == 0:
                continue
            
            id = match.group(1)
            
            subscription = self.station_subs.get(id)
            
            process = self.stations.get(id)
            
            if process is not None:
                if self.last_status_message.get(id, float('-inf')) < time.monotonic() - self.get_parameter('station_lifetime').value:
                    self.get_logger().warn(f"Station {id} has not sent a status message in {self.get_parameter('station_lifetime').value} seconds, stopping its launch")
                    self.kill_station(id)
                    for other_id in self.last_status_message:
                        self.last_status_message[other_id] = time.monotonic()  # Reset the last status message time for all stations to avoid killing them immediately after a relaunch
                    
                # Already subscribed to this station's status topic, no need to relaunch
                continue
                
            if subscription is None:
                self.get_logger().info(f"Discovered new ESP station {topic_name}, subscribing to its status topic")
                subscription = self.create_subscription(
                    msg_type=StationStatus,
                    topic=topic_name,
                    callback=self.station_status_callback,
                    qos_profile=10,
                )
                self.station_subs[id] = subscription
                self.last_status_message[id] = time.monotonic()
            
    @staticmethod
    def signal_launch(process: subprocess.Popen, sig: int) -> None:
        """Signal the launch's whole process group, so its nodes get the signal even if the launch doesn't forward it."""
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            pass  # Everything in the group has already exited

    def kill_station(self, id: str) -> None:
        process = self.stations.get(id)
        if process is not None:
            self.signal_launch(process, signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.signal_launch(process, signal.SIGKILL)
                process.wait()
            del self.stations[id]

        if id in self.last_spawn:
            del self.last_spawn[id]

        # Free the namespace so the next station with this controller can reuse it
        self.namespaces.pop(id, None)
        
    def spawn_station_node(self, msg: StationStatus) -> None:
        controller = next((c for c in self.supported_station_controllers if c['name'] == msg.controller_name), None)
        if controller is None:
            self.get_logger().error(f"No station controller found for ESP station {msg.station_identifier} with controller name '{msg.controller_name}'")
            return
        
        excutable_name = controller.get('excutable_name', None)
        if excutable_name is None:
            self.get_logger().error(f"No excutable_name defined for station controller '{msg.controller_name}'")
            return
        
        namespace = controller.get('namespace', None)
        if namespace is None:
            self.get_logger().error(f"No namespace defined for station controller '{msg.controller_name}'")
            return
        
        margins = json.dumps(controller.get('operation_margins', ''))
        
        cycle_time = controller.get('cycle_time', None)
        if cycle_time is None:
            self.get_logger().error(f"No cycle_time defined for station controller '{msg.controller_name}'")
            return
        
        required_signals = controller.get('required_signals', None)
        if required_signals is None:
            self.get_logger().error(f"No required_signals defined for station controller '{msg.controller_name}'")
            return
        
        # A relaunch of the same station reuses its namespace, otherwise take the first free
        # one of namespace, namespace_1, namespace_2, ...
        self.namespaces.pop(msg.station_identifier, None)
        used = set(self.namespaces.values())
        base_namespace = namespace
        namespace_index = 0
        while namespace in used:
            namespace_index += 1
            namespace = f"{base_namespace}_{namespace_index}"
        self.namespaces[msg.station_identifier] = namespace
        
        # Lists are passed as JSON so the launch file can json.loads them back
        supported_operations = list(msg.supported_operations)
        capacity_keys = list(msg.max_capacity_keys)
        capacity_values = list(msg.max_capacity_values)
        required_signals = json.dumps(list(required_signals))
        robot_ip = json.dumps(msg.robot_ip)
        
        postion = json.dumps(msg.position)
        rotation = msg.rotation
        
        cmd = ['ros2', 'launch', self.launch_package, self.launch_file, f'excutable_name:={excutable_name}', f'namespace:={namespace}', f'robot_ip:={robot_ip}',f'station_id:={msg.station_identifier}', f'supported_operations:={supported_operations}', f'capacity_keys:={capacity_keys}', f'capacity_values:={capacity_values}', f'cycle_time:={cycle_time}', f'position:={postion}', f'rotation:={rotation}', f'operation_margins:={margins}', f'required_signals:={required_signals}']
        self.get_logger().info(f'Launching station {msg.station_identifier}: {" ".join(cmd)}')
        self.last_spawn[msg.station_identifier] = time.monotonic()
        # Own process group, so kill_station can signal the launch and its nodes together
        self.stations[msg.station_identifier] = subprocess.Popen(cmd, start_new_session=True)

    def stop_stations(self) -> None:
        """SIGINT every launch so it shuts its nodes down cleanly, then kill whatever is left."""
        processes = list(self.stations.values())
        for process in processes:
            self.signal_launch(process, signal.SIGINT)
        for process in processes:
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.signal_launch(process, signal.SIGKILL)
                process.wait()
        self.stations.clear()
        self.namespaces.clear()

    def destroy_node(self) -> None:
        self.stop_stations()
        super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = StationManager()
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
