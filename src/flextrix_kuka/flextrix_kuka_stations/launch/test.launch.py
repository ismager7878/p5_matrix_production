# This file takes a hardcoded approach from kuka_common_moveit/test_bringup.launch.py

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():

   #KUKA launch med moveit2     
    moveit_setup_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('kuka_common_moveit'), 'launch', 'bringup.launch.py'])),
        launch_arguments={
            "robot_name": "kuka_test_moveit_setup",
            "controllers_file": "kuka_6dof_controllers.yaml",
            "initial_positions_file": "initial_positions.yaml",
            "description_package": "kuka_kr3_support",
            "description_macro_file": "kr3r540_macro.xacro",
            "use_eki_communication": "false",
            "eki_robot_ip": "127.0.0.1",
            "eki_robot_port": "54600",
            "use_rsi_communication": "false",
            "rsi_listen_ip": "127.0.0.1",
            "rsi_listen_port": "49152",
            "use_mock_hardware": "true",
        }.items(),
    )

    # RobotMover action server (flextrix)
    robot_mover_node = Node(
        package='flextrix_kuka_stations',
        executable='kuka_mover',
        name='kuka1',
        output='screen',
    )

    return LaunchDescription([moveit_setup_bringup_launch, robot_mover_node])
