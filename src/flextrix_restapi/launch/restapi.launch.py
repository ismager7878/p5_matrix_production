
import os

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterFile
from launch_ros.parameter_descriptions import ParameterValue

from launch import LaunchDescription
from launch.actions import LogInfo, ExecuteProcess
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution

from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    ld = LaunchDescription()
    
    regenerate_interface_set = ExecuteProcess(
        cmd=["rm", "-R","\"./node_modules/rclnodejs/generated\"","&&","node", "-e" ,"'require(\"./node_modules/rclnodejs/rosidl_gen/index.cjs\").generateAll(true)'"],
        cwd="/home/ws",
        output='screen',
        shell=True
    )

    server_config_path = os.path.join(get_package_share_directory("flextrix_restapi"), "config", "web.json")
    
    start_server = ExecuteProcess(
        cmd=["npx", "rclnodejs-web", server_config_path],
        output='screen',
        shell=True
    )
    
    
    start_server_after_regenerate = RegisterEventHandler(
        OnProcessExit(
            target_action=regenerate_interface_set,
            on_exit=[start_server],
        )
    )

    ld.add_action(regenerate_interface_set)
    ld.add_action(start_server_after_regenerate)

    return ld