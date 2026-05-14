from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    config_file = os.path.join(
        get_package_share_directory("mag658_driver"),
        "config",
        "mag658_driver.yaml"
    )

    return LaunchDescription([
        Node(
            package="mag658_driver",
            executable="mag658_node",
            name="mag658_node",
            output="screen",
            parameters=[config_file]
        )
    ])