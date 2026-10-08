#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            Node(
                package='flextrix_stations',
                executable='laser_station',
                name='laser_station',
                output='screen',
            ),
        ]
    )
