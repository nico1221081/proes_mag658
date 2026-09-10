"""Abre uma janela com as imagens da camara do robo.

Precisa de estar na mesma rede do robo, com o ROS 2 a comunicar diretamente.
Fora dessa situacao usa-se o operator_console, que recebe as imagens pela
ponte TCP.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    image_topic = LaunchConfiguration("image_topic")

    return LaunchDescription([
        DeclareLaunchArgument(
            "image_topic",
            default_value="/camera/image_raw",
            description="sensor_msgs/Image topic to display",
        ),
        Node(
            package="uagv",
            executable="camera_viewer",
            name="camera_viewer",
            output="screen",
            parameters=[{"image_topic": image_topic}],
        ),
    ])
