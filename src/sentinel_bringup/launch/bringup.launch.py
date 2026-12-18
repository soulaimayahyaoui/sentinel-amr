"""One command to run the whole Sentinel stack in simulation.

  ros2 launch sentinel_bringup bringup.launch.py mode:=explore   # map the warehouse
  ros2 launch sentinel_bringup bringup.launch.py mode:=patrol    # patrol a known map

Layers (bottom -> top):
  Gazebo + robot  ->  EKF  ->  SLAM or AMCL  ->  Nav2  ->  safety + autonomy  ->  RViz
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            LogInfo, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _include(pkg: str, file: str, args: dict | None = None):
    """Include a launch file inside a scoped group.

    In ROS 2 Humble, launch configurations declared by an included file leak
    into the parent context (e.g. gazebo_ros declares params_file:=''), which
    would silently override the defaults of the files included after it.
    A scoped GroupAction keeps every layer isolated.
    """
    path = os.path.join(get_package_share_directory(pkg), 'launch', file)
    return GroupAction(
        scoped=True,
        actions=[IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                          launch_arguments=(args or {}).items())],
    )


def generate_launch_description():
    pkg_nav = get_package_share_directory('sentinel_navigation')

    mode = LaunchConfiguration('mode')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    map_yaml = LaunchConfiguration('map')
    slam = PythonExpression(["'true' if '", mode, "' == 'explore' else 'false'"])

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='patrol',
                              description="'explore' (SLAM + frontiers) or 'patrol' (AMCL + route)"),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo client window'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg_nav, 'maps', 'warehouse.yaml'),
                              description='Map used in patrol mode'),

        LogInfo(msg=['Sentinel AMR starting in mode: ', mode]),

        # 1. simulation
        _include('sentinel_gazebo', 'sim.launch.py', {'gui': gui}),

        # 2. state estimation
        _include('sentinel_navigation', 'ekf.launch.py'),

        # 3-4. localization / mapping + Nav2 (give Gazebo time to spawn the robot)
        TimerAction(period=5.0, actions=[
            _include('sentinel_navigation', 'navigation.launch.py',
                     {'slam': slam, 'map': map_yaml}),
        ]),

        # 5. autonomy layer
        TimerAction(period=8.0, actions=[
            _include('sentinel_autonomy', 'autonomy.launch.py', {'mode': mode}),
        ]),

        # 6. visualisation
        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-d', os.path.join(pkg_nav, 'rviz', 'navigation.rviz')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(rviz),
            output='log',
        ),
    ])
