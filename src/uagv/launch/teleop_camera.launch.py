"""Arranca o lado do operador: teleoperacao pelo teclado e vista da camara.

Corre na maquina do operador, nao no robo, e assume comunicacao direta por
ROS 2 com o robo ja em funcionamento.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration("config")
    image_topic = LaunchConfiguration("image_topic")
    start_motor = LaunchConfiguration("start_motor")
    start_viewer = LaunchConfiguration("start_viewer")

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
        DeclareLaunchArgument(
            "image_topic",
            default_value="/camera/image_raw",
            description="sensor_msgs/Image topic to display",
        ),
        DeclareLaunchArgument(
            "start_motor",
            default_value="true",
            description="Start the motor driver node",
        ),
        DeclareLaunchArgument(
            "start_viewer",
            default_value="true",
            description="Start the OpenCV camera viewer",
        ),
        Node(
            package="uagv",
            executable="motor_driver",
            name="uagv_motor_node",
            output="screen",
            parameters=[config],
            condition=IfCondition(start_motor),
        ),
        Node(
            package="uagv",
            executable="camera_viewer",
            name="camera_viewer",
            output="screen",
            parameters=[config, {"image_topic": image_topic}],
            condition=IfCondition(start_viewer),
        ),
    ])
