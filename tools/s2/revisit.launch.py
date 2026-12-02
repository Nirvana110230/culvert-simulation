"""Bring up the existing R3.4 and continuous-localization nodes together."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    run = LaunchConfiguration('run')
    params = lambda name: PathJoinSubstitution([run, name])
    r34 = Node(package='culvert_localization', executable='localizer_r3',
               parameters=[params('localizer.yaml')], output='screen')
    continuous = Node(package='culvert_livo_adapter', executable='culvert_continuous_localization_node',
                      parameters=[params('continuous.yaml')], output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('run'),
        RegisterEventHandler(OnProcessExit(target_action=r34, on_exit=[Shutdown()])),
        RegisterEventHandler(OnProcessExit(target_action=continuous, on_exit=[Shutdown()])),
        r34, continuous,
    ])
