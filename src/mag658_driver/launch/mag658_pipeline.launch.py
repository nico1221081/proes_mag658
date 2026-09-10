"""Arranca a cadeia MAG658 completa: driver, analise, localizacao e navegacao.

O mag_view fica de fora de proposito. Precisa de um terminal interativo
(modo cbreak) e um node lancado por launch nao tem stdin util, por isso
corre-se a parte com:

    ros2 run mag_view_py mag_view_node
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config_file = os.path.join(
        get_package_share_directory("mag658_driver"),
        "config",
        "mag658_driver.yaml"
    )

    with_navigation = LaunchConfiguration("with_navigation")

    return LaunchDescription([
        DeclareLaunchArgument(
            "with_navigation",
            default_value="false",
            description="Arrancar tambem o mag_navigation, que publica em /cmd_vel",
        ),

        Node(
            package="mag658_driver",
            executable="mag658_node",
            name="mag658_node",
            output="screen",
            parameters=[config_file]
        ),

        Node(
            package="mag_analysis_py",
            executable="mag_analysis_node",
            name="mag_analysis",
            output="screen",
        ),

        Node(
            package="mag_localization_py",
            executable="mag_localization_node",
            name="mag_localization",
            output="screen",
        ),

        # Fica desligado por omissao. Este node publica em /cmd_vel e nao
        # convem que o robo se mexa so por se ter arrancado a cadeia.
        Node(
            package="mag_navigation_py",
            executable="mag_navigation_node",
            name="mag_navigation",
            output="screen",
            condition=IfCondition(with_navigation),
        ),
    ])
