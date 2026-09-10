"""Arranca tudo o que corre a bordo do robo.

Motores, camara e ponte TCP de uma vez. E este o launch que se usa no
Raspberry Pi quando se vai conduzir o robo a partir do portatil.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration("config")
    camera_launch = LaunchConfiguration("camera_launch")
    fastdds_profile = LaunchConfiguration("fastdds_profile")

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
            "camera_launch",
            default_value=PathJoinSubstitution([
                FindPackageShare("camera_bringup"),
                "launch",
                "camera.launch.py",
            ]),
            description="Camera launch file to include on the Raspberry Pi",
        ),
        DeclareLaunchArgument(
            "fastdds_profile",
            default_value=PathJoinSubstitution([
                FindPackageShare("uagv"),
                "config",
                "fastdds_pi.xml",
            ]),
            description="Fast DDS XML profile forcing the Raspberry Pi Wi-Fi interface",
        ),
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET"),
        SetEnvironmentVariable("ROS_STATIC_PEERS", ""),
        SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", fastdds_profile),
        SetEnvironmentVariable("FASTDDS_DEFAULT_PROFILES_FILE", fastdds_profile),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(camera_launch),
        ),
        Node(
            package="uagv",
            executable="motor_driver",
            name="uagv_motor_node",
            output="screen",
            parameters=[config],
        ),
        Node(
            package="uagv",
            executable="robot_tcp_bridge",
            name="robot_tcp_bridge",
            output="screen",
            parameters=[config],
        ),
    ])
