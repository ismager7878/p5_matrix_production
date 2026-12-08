from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            Node(
                package='flextrix_stations',
                executable='gripper_interface',
                name='gripper_interface',
                output='screen',
            ),
            Node(
                package='flextrix_stations',
                executable='station_manager',
                name='station_manager',
                output='screen',
            ),
        ]
    )
