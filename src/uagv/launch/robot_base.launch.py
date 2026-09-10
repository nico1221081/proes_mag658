"""Arranca so o controlador dos motores do UAGV.

E o minimo para o robo responder a /cmd_vel: sem camara e sem ponte TCP.
Usa-se quando se quer conduzir pelo teclado a partir da propria maquina, ou
quando se esta a testar so a parte de controlo.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration("config")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=PathJoinSubstitution([
                FindPackageShare("uagv"),
                "config",
                "uagv.yaml",
            ]),
            description="YAML file with UAGV ROS2 parameters",
        ),
        Node(
            package="uagv",
            executable="motor_driver",
            name="uagv_motor_node",
            output="screen",
            parameters=[config],
        ),
    ])
