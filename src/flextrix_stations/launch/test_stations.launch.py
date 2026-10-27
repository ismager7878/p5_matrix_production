#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node


# namespace -> capabilities and cycle time of each fake station
STATIONS = {
    'cover': {'mount_back': True, 'mount_front': True, 'unload_phone': True, 'cycle_time': 5.0},
    'pcb': {'mount_pcb': True, 'cycle_time': 4.0},
    'fuse': {'mount_fuse': True, 'cycle_time': 3.0},
    'inspection': {'inspection': True, 'cycle_time': 2.0},
    'laser': {'laser': True, 'cycle_time': 6.0},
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
