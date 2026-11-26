
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    ld = LaunchDescription()

    regenerate_interface_set = ExecuteProcess(
        cmd=[
            "node",
            "-e",
            'require("./node_modules/rclnodejs/rosidl_gen/index.cjs").generateAll(true)',
        ],
        cwd="/home/ws",
        output='screen',
        shell=False,
    )

    server_config_path = os.path.join(get_package_share_directory("flextrix_restapi"), "config", "web.json")

    start_server = ExecuteProcess(
        cmd=[
            "node",
            "/home/ws/node_modules/rclnodejs/bin/rclnodejs-web.js",
            server_config_path,
        ],
        cwd="/home/ws",
        output='screen',
        shell=False,
    )

    start_server_after_regenerate = RegisterEventHandler(
        OnProcessExit(
            target_action=regenerate_interface_set,
            on_exit=[start_server],
        )
    )

    read_esp = Node(
            package="flextrix_restapi",
            executable="read_esp.py",
            name="read_esp",
            output="screen",
        )

    esp_cmd = Node(
        package="flextrix_restapi",
        executable="esp_cmd.py",
        name="esp_cmd",
        output="screen",
    )

    esp_cmd_array = Node(
        package="flextrix_restapi",
        executable="esp_cmd_array.py",
        name="esp_cmd_array",
        output="screen",
    )

    ld.add_action(regenerate_interface_set)
    ld.add_action(start_server_after_regenerate)
    # ld.add_action(read_esp)
    # ld.add_action(esp_cmd)
    # ld.add_action(esp_cmd_array)

    return ld