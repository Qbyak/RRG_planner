"""
Launch Nav2 with the RRG global planner plugin on TurtleBot3 (Gazebo simulation).

Usage:
  ros2 launch rrg_planner rrg_turtlebot_launch.py use_sim_time:=True map:=/path/to/map.yaml
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():

    pkg_rrg      = get_package_share_directory('rrg_planner')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    # ---- Arguments ---------------------------------------------------------
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='True',
        description='Use simulation (Gazebo) clock')

    map_arg = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(pkg_nav2_bringup, 'maps', 'turtlebot3_world.yaml'),
        description='Full path to map YAML file')

    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg_rrg, 'params', 'nav2_params.yaml'),
        description='Full path to Nav2 params file')

    # ---- Nav2 bringup ------------------------------------------------------
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'map':          LaunchConfiguration('map'),
            'params_file':  LaunchConfiguration('params_file'),
        }.items()
    )

    return LaunchDescription([
        use_sim_time_arg,
        map_arg,
        params_arg,
        nav2_bringup,
    ])
