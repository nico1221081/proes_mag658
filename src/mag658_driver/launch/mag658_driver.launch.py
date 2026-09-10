"""Arranca so o driver do MAG658.

Carrega os parametros do mag658_driver.yaml e fica a espera. A aquisicao nao
comeca sozinha: e preciso chamar /mag658/set_streaming, ou por auto_start a
true no ficheiro de parametros.
"""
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