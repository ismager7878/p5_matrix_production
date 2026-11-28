from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from flextrix_msgs.msg import Station

# namespace -> supported process types, stock (capacity), cycle time and [x, y] position of each fake station.
# Process types without a capacity entry are unlimited
STATIONS = {
    'laser': {'station_id': 'a0d09e1379734fd6a2ec5d9eb5d99afb','supported_operations': [Station.LASER], 'cycle_time': 1.0, 'position': [1, 2], 'operation_margins': '48,28,48,28', 'rotation': -90},
}


def launch_stations(context):
    """Launch the station whose station_id matches the argument, or all stations if it is empty."""
    station_id = LaunchConfiguration('station_id').perform(context)
    selected = {
        namespace: params
        for namespace, params in STATIONS.items()
        if not station_id or params['station_id'] == station_id
    }

    if not selected:
        return [LogInfo(msg=f"No laser station configured with station_id '{station_id}' in laser_station_launch.py")]

    return [
        Node(
            package='flextrix_stations',
            executable='laser_station.py',
            name='laser_station',
            namespace=f'station/{namespace}',
            parameters=[params],
            output='screen',
        )
        for namespace, params in selected.items()
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'station_id',
                default_value='',
                description='Only launch the station with this station_id (ESP UUID). Empty launches all stations.',
            ),
            OpaqueFunction(function=launch_stations),
        ]
    )
