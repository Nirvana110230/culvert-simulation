"""Wire the actual Nav2 controller through C++ arbitration to the simulated tracks."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def setup(context):
    run = Path(LaunchConfiguration('run').perform(context))
    route = Path(LaunchConfiguration('route').perform(context))
    upstream = Path(LaunchConfiguration('upstream').perform(context))
    source = upstream / 'scripts/route_navigation'
    params = yaml.safe_load((source / 'nav2/nav2.yaml').read_text())
    costmap = params['local_costmap']['local_costmap']['ros__parameters']
    costmap['footprint'] = '[[0.40,0.30],[0.40,-0.30],[-0.40,-0.30],[-0.40,0.30]]'
    params_path = run / 'nav2_sil.yaml'
    params_path.write_text(yaml.safe_dump(params))
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(source / 'nav2/nav2.launch.py')),
        launch_arguments={'map': str(route / 'corridor.yaml'), 'params_file': str(params_path)}.items(),
    )
    control = Node(package='culvert_route_control', executable='route_motion_gate',
                   parameters=[{'mode': 'simulation', 'use_sim_time': True}],
                   remappings=[('/culvert_test/navigation/safe_cmd_vel', '/s1/control/cmd_vel')],
                   output='screen')
    obstacle = ExecuteProcess(cmd=['python3', str(Path(__file__).with_name('obstacles.py')),
                                   str(run / 'resolved.json')], output='screen')
    required = [control, obstacle]
    if (route / 'route.json').is_file():
        required.append(ExecuteProcess(
            cmd=['python3', str(Path(__file__).with_name('route_sil.py')), str(source),
                 '--route', str(route / 'route.json'), '--mode', 'simulation',
                 '--ros-args', '-p', 'use_sim_time:=true'], output='screen'))
    return [nav2, *[RegisterEventHandler(OnProcessExit(target_action=node, on_exit=[Shutdown()]))
                    for node in required], *required]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('run'), DeclareLaunchArgument('route'),
        DeclareLaunchArgument('upstream'), OpaqueFunction(function=setup),
    ])
