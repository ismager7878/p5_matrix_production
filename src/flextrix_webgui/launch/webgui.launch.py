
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
    
    server_dir = os.path.join(get_package_share_directory("flextrix_webgui"), "public")
    
    start_web_gui = ExecuteProcess(
        cmd=["cd", server_dir, "&&", "python3", "-m", "http.server", "8001"],
        cwd="/home/ws",
        output='screen',
        shell=True
    )
    
    ld.add_action(start_web_gui)

    return ld