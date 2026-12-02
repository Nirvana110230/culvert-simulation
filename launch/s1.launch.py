"""ROS Launch wrapper for the same managed run used by start.sh."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    root = Path(__file__).resolve().parents[1]
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='real-short'),
        DeclareLaunchArgument('profile', default_value='low'),
        DeclareLaunchArgument('mode', default_value='--headless'),
        ExecuteProcess(
            cmd=['bash', str(root/'start.sh'), '--foreground', LaunchConfiguration('mode'),
                 '--world', LaunchConfiguration('world'), '--profile', LaunchConfiguration('profile')],
            output='screen'),
    ])
