from launch import LaunchDescription
from launch_ros.actions import Node

from flextrix_msgs.msg import Station


STATIONS = {
    # 'human_unload': {'supported_operations': [Station.UNLOAD_PHONE], 'cycle_time': 4.0, 'position': [1, 4],'operation_margins': '0,0,0,0'},
    # 'human_pcb': {'supported_operations': [Station.MOUNT_PCB], 'cycle_time': 4.0, 'position': [1, 4], 'operation_margins': '0,0,0,0'},  # 10cm margin on all sides
    # 'human_fuse': {'supported_operations': [Station.MOUNT_FUSE], 'cycle_time': 4.0, 'position': [1, 4], 'operation_margins': '0,0,0,0'},  # 10cm margin on all sides
    'inspection': {'supported_operations': [Station.INSPECTION, Station.INSPECTION_2], 'cycle_time': 0.3, 'position': [2, 1]}
}

def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            Node(
                package='flextrix_stations',
                executable='test_station',
                name='test_station',
                namespace=f'station/{namespace}',
                parameters=[params],
                output='screen',
            )
            for namespace, params in STATIONS.items()
        ]
    )
