"""Autonomy layer. mode:=explore -> frontier exploration, mode:=patrol -> patrol + KPIs.
The safety governor runs in both modes (it sits between Nav2 and the wheels)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('sentinel_autonomy')
    params = LaunchConfiguration('autonomy_params_file')
    waypoints = LaunchConfiguration('waypoints_file')
    mode = LaunchConfiguration('mode')

    is_patrol = IfCondition(PythonExpression(["'", mode, "' == 'patrol'"]))
    is_explore = IfCondition(PythonExpression(["'", mode, "' == 'explore'"]))

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='patrol',
                              description="'patrol' or 'explore'"),
        DeclareLaunchArgument('autonomy_params_file',
                              default_value=os.path.join(pkg, 'config', 'autonomy.yaml')),
        DeclareLaunchArgument('waypoints_file',
                              default_value=os.path.join(pkg, 'config', 'patrol_waypoints.yaml')),

        Node(package='sentinel_autonomy', executable='safety_governor',
             parameters=[params], output='screen'),

        Node(package='sentinel_autonomy', executable='patrol_manager',
             parameters=[params, {'waypoints_file': waypoints}],
             output='screen', condition=is_patrol),
        Node(package='sentinel_autonomy', executable='mission_recorder',
             parameters=[params], output='screen', condition=is_patrol),

        Node(package='sentinel_autonomy', executable='frontier_explorer',
             parameters=[params], output='screen', condition=is_explore),
    ])
