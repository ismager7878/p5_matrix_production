from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from flextrix_msgs.msg import Station
import json




def launch_station(context):
    """Launch the station whose station_id matches the argument, or all stations if it is empty."""
    excutable_name = LaunchConfiguration('excutable_name').perform(context)
    namespace = LaunchConfiguration('namespace').perform(context)
    
    station_id = LaunchConfiguration('station_id').perform(context)
    cycle_time = LaunchConfiguration('cycle_time').perform(context)
    position = LaunchConfiguration('position').perform(context)
    rotation = LaunchConfiguration('rotation').perform(context)
    operation_margins = LaunchConfiguration('operation_margins').perform(context)
    no_go_fence = LaunchConfiguration('no_go_fence').perform(context)
    required_signals = LaunchConfiguration('required_signals').perform(context)
    capacity_keys = LaunchConfiguration('capacity_keys').perform(context)
    capacity_values = LaunchConfiguration('capacity_values').perform(context)
    supported_operations = LaunchConfiguration('supported_operations').perform(context)
    robot_ip = LaunchConfiguration('robot_ip').perform(context)
    

    parameters = {
        'station_id': station_id,
        'cycle_time':float(cycle_time),
        'position': json.loads(position),
        'rotation': int(rotation),
        'operation_margins': json.loads(operation_margins),
        'no_go_fence': json.loads(no_go_fence),
        'required_signals': json.loads(required_signals),
        'capacity_keys': json.loads(capacity_keys),
        'capacity_values': json.loads(capacity_values),
        'supported_operations': json.loads(supported_operations),
        'robot_ip': json.loads(robot_ip),
    }

    # The list arguments arrive as JSON strings. ROS can't infer a type for an empty list,
    # so empty ones are left out and the controller falls back to its default.
    for name in ('capacity_keys', 'capacity_values', 'required_signals', 'supported_operations'):
        if not parameters[name]:
            del parameters[name]

    return [
        Node(
            package='flextrix_stations',
            executable=excutable_name,
            name='laser_station',
            namespace=f'station/{namespace}',
            parameters=[parameters],
            output='screen',
        )
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'station_id',
                default_value='',
                description='Only launch the station with this station_id (ESP UUID). Empty launches all stations.',
            ),
            DeclareLaunchArgument(
                'namespace',
                default_value='',
                description='The namespace for the station node.',
            ),
            DeclareLaunchArgument(
                'supported_operations',
                default_value='[]',
                description='The supported operations for the station.',
            ),
            DeclareLaunchArgument(
                'capacity_keys',
                default_value='[]',
                description='The capacity keys for the station.',
            ),
            DeclareLaunchArgument(
                'capacity_values',
                default_value='[]',
                description='The capacity values for the station.',
            ),
            DeclareLaunchArgument(
                'cycle_time',
                default_value='1.0',
                description='The cycle time for the station.',
            ),
            DeclareLaunchArgument(
                'position',
                default_value='0,0',
                description='The position of the station.',
            ),
            DeclareLaunchArgument(
                'rotation',
                default_value='0',
                description='The rotation of the station.',
            ),
            DeclareLaunchArgument(
                'operation_margins',
                default_value='',
                description='The operation margins for the station.',
            ),
            DeclareLaunchArgument(
                'no_go_fence',
                default_value='""',
                description='Optional permanent no-go area as JSON string "x_min,y_min,x_max,y_max" in mm from the station flyway corner, see Station.msg.',
            ),
            DeclareLaunchArgument(
                'required_signals',
                default_value='[]',
                description='The required signals for the station.',
            ),
            DeclareLaunchArgument(
                'excutable_name',
                default_value='',
                description='The name of the station controller node to launch.',
            ),
            DeclareLaunchArgument(
                'robot_ip',
                default_value='',
                description='The IP address of the robot, used to connect to the ESP.',
            ),

            OpaqueFunction(function=launch_station),
        ]
    )
