import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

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

    ld.add_action(ip_param)

    ip = LaunchConfiguration('pmc_ip')

    ld.add_action(include_launch('flextrix_pmc', 'pmc.launch.py', {'pmc_ip': ip}))
    ld.add_action(include_launch('flextrix_restapi', 'restapi.launch.py'))
    ld.add_action(include_launch('flextrix_webgui', 'webgui.launch.py'))

    return ld
