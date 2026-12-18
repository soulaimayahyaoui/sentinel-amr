"""Localization + Nav2.

  slam:=true   SLAM Toolbox builds the map live (exploration)
  slam:=false  map_server + AMCL localize on a saved map (patrol)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_nav = get_package_share_directory('sentinel_navigation')
    nav2_launch_dir = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')

    slam = LaunchConfiguration('slam')
    map_yaml = LaunchConfiguration('map')
    params = LaunchConfiguration('nav2_params_file')
    slam_params = LaunchConfiguration('slam_params_file')

    common = {'use_sim_time': 'true', 'params_file': params,
              'autostart': 'true', 'use_composition': 'False'}

    return LaunchDescription([
        DeclareLaunchArgument('slam', default_value='false'),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg_nav, 'maps', 'warehouse.yaml')),
        DeclareLaunchArgument('nav2_params_file',
                              default_value=os.path.join(pkg_nav, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('slam_params_file',
                              default_value=os.path.join(pkg_nav, 'config', 'slam_params.yaml')),

        # --- live mapping
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            parameters=[slam_params, {'use_sim_time': True}],
            output='screen',
            condition=IfCondition(slam),
        ),

        # --- localization on a known map
        GroupAction(scoped=True, condition=UnlessCondition(slam), actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_launch_dir, 'localization_launch.py')),
                launch_arguments={**common, 'map': map_yaml}.items(),
            ),
        ]),

        # --- planners, controller, behaviours, BT navigator
        GroupAction(scoped=True, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_launch_dir, 'navigation_launch.py')),
                launch_arguments=common.items(),
            ),
        ]),
    ])
