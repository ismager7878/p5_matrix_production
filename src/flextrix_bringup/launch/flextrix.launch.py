import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
#inport conditions
from launch.conditions import IfCondition, UnlessCondition  

from ament_index_python.packages import get_package_share_directory


def include_launch(package, launch_file, launch_arguments=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(package), 'launch', launch_file)),
        launch_arguments=(launch_arguments or {}).items(),
    )


def generate_launch_description():
    ld = LaunchDescription()

    ip_param = DeclareLaunchArgument(
        'pmc_ip',
        default_value=os.getenv("PMC_IP_ADDRESS", ""),
        description='IP address of the PMC'
    )
    
    offline_param = DeclareLaunchArgument(
        'offline_mode',
        default_value=os.getenv("OFFLINE_MODE", "false"),
        description='Set to true to run in offline mode'
    )

    ld.add_action(ip_param)
    ld.add_action(offline_param)

    ip = LaunchConfiguration('pmc_ip')
    offline = LaunchConfiguration('offline_mode')
    
    
    ld.add_action(include_launch('flextrix_pmc', 'pmc.launch.py', {'pmc_ip': ip}))
    ld.add_action(include_launch('flextrix_restapi', 'restapi.launch.py'))
    ld.add_action(include_launch('flextrix_webgui', 'webgui.launch.py'))
    
    #Launches only when online mode
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('flextrix_stations'), 'launch', 'station_manager.launch.py')),
        condition=UnlessCondition(offline)
    ))
    
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('flextrix_stations'), 'launch', 'inspection_station.py')),
        condition=UnlessCondition(offline)
    ))
    

    return ld
