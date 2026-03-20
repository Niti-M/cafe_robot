#!/usr/bin/env python3
"""
cafe_bringup.launch.py
======================
Master launch file — starts everything:
  - cafe_robot_full.launch.py (Gazebo + Nav2 + RViz)
  - butler.launch.py (Butler node)

Usage:
  ros2 launch cafe_robot cafe_bringup.launch.py
  ros2 launch cafe_robot cafe_bringup.launch.py rviz:=false
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    pkg_cafe_robot = get_package_share_directory('cafe_robot')

    # ── Arguments ─────────────────────────────────────────────────────────────
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Launch RViz2')

    butler_params_arg = DeclareLaunchArgument(
        'butler_params_file',
        default_value=os.path.join(
            pkg_cafe_robot, 'config', 'butler_params.yaml'),
        description='Butler node params file')

    # ── Block 1: Gazebo + Nav2 + RViz  (t = 0s) ───────────────────────────────
    gazebo_nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_cafe_robot, 'launch',
                         'cafe_robot_full.launch.py')),
        launch_arguments={
            'rviz':   LaunchConfiguration('rviz'),
            'butler': 'false',          # butler started separately below
        }.items(),
    )

    # ── Block 2: Butler node  (t = 18s) ───────────────────────────────────────
    # Delayed 18s so Nav2 is fully active before butler tries to send goals
    butler = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_cafe_robot, 'launch',
                         'butler.launch.py')),
        launch_arguments={
            'butler_params_file': LaunchConfiguration('butler_params_file'),
        }.items(),
    )

    return LaunchDescription([
        rviz_arg,
        butler_params_arg,

        # t=0   Gazebo + Nav2 + RViz
        gazebo_nav2,

        # t=18  Butler node (after Nav2 is fully ready)
        TimerAction(period=18.0, actions=[butler]),
    ])