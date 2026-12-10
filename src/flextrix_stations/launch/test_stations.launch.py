from launch import LaunchDescription
from launch_ros.actions import Node

from flextrix_msgs.msg import Station


COVER_STOCK = 20  # covers of each colour a cover station starts with

def cover_station(colors: list[str], cycle_time: float, position: list[int], rotation: int=0) -> dict:
    """Cover station that mounts back and front covers in the given colours and unloads phones."""
    covers = [getattr(Station, f'MOUNT_{side}_{color.upper()}') for color in colors for side in ('BACK', 'FRONT')]
    return {
        'supported_operations': covers + [Station.UNLOAD_PHONE],
        'capacity_keys': covers,
        'capacity_values': [COVER_STOCK] * len(covers),
        'cycle_time': cycle_time,
        'position': position,
        'rotation': rotation,
    }


# namespace -> supported process types, stock (capacity), cycle time and [x, y] position of each fake station.
# Process types without a capacity entry are unlimited
STATIONS = {
    'load_unload_station': cover_station(['black'], 2.0, [1, 1]),
    'load_unload_station_1': cover_station(['black', 'red'], 2.0, [3, 1]),
    'pcb_robot_station': {'supported_operations': [Station.MOUNT_PCB], 'capacity_keys': [Station.MOUNT_PCB], 'capacity_values': [50],'cycle_time': 1.0, 'position': [3, 2], 'rotation': 90, 'operation_margins': '15,15,15,15'},  # 10cm margin on all sides
    'fuse_station': {'supported_operations': [Station.MOUNT_FUSE], 'capacity_keys': [Station.MOUNT_FUSE], 'capacity_values': [100], 'cycle_time': 1.0, 'position': [3, 3], 'operation_margins': '40,0,0,0', 'rotation': 90},  # 10cm margin on all sides
    'inspection': {'supported_operations': [Station.INSPECTION, Station.INSPECTION_2], 'cycle_time': 0.3, 'position': [2, 1]},
    'laser_station': {'supported_operations': [Station.DRILL_HOLE], 'cycle_time': 1.0, 'position': [1, 2], 'operation_margins': '48,28,48,28', 'rotation': -90},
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