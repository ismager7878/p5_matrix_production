import os

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterFile
from launch_ros.parameter_descriptions import ParameterValue

from launch import LaunchDescription
from launch.actions import LogInfo, ExecuteProcess
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution

from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    ld = LaunchDescription()
    
    ip_param = DeclareLaunchArgument(
        'pmc_ip',
        default_value=os.getenv("PMC_IP_ADDRESS", ""),
        description='IP address of the PMC'
    )
    
    ld.add_action(ip_param)
    
    ip = LaunchConfiguration('pmc_ip') 
    
    urdf_generator_path = os.path.join(get_package_share_directory("flextrix_pmc"), "flextrix_pmc", "flyway_setup_urdf_generator.py")
    
    urdf_generator_process = ExecuteProcess(
        cmd=['python3', urdf_generator_path, ip],
        output='screen',
        shell=True
    )
   
   # open launch file
    urdf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("flextrix_description"), 'launch', 'urdf.launch.py'))
    )
    
    pmc_node = Node(
        package='flextrix_pmc',
        executable='pmc_node',
        name='pmc_node',
        output='screen',
        parameters=[{'pmc_ip': ip}]
    )
    
    planner_node = Node(
        package='flextrix_pmc',
        executable='planner',
        name='planner',
        output='screen',
    )
    
    ld.add_action(urdf_generator_process)
    ld.add_action(urdf_launch)
    ld.add_action(pmc_node)
    ld.add_action(planner_node)
    
    return ld