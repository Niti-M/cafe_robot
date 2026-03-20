#!/usr/bin/env python3
"""
cafe_robot_full.launch.py
=========================
Launches everything needed to run the cafe robot:
  1. Gazebo (GZ Sim 7)
  2. Robot state publisher + bridges
  3. Nav2 (with saved map)
  4. RViz2

Usage:
  ros2 launch cafe_robot cafe_robot_full.launch.py
  ros2 launch cafe_robot cafe_robot_full.launch.py rviz:=false
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    pkg_cafe_robot   = get_package_share_directory('cafe_robot')
    pkg_ros_gz_sim   = get_package_share_directory('ros_gz_sim')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    share_parent = os.path.dirname(pkg_cafe_robot)

    # ── Environment ───────────────────────────────────────────────────────────
    set_ign_resource = SetEnvironmentVariable(
        'IGN_GAZEBO_RESOURCE_PATH', share_parent)
    set_gz_resource = SetEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', share_parent)

    # ── Launch arguments ──────────────────────────────────────────────────────
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true')

    world_arg = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(
            pkg_cafe_robot, 'worlds', 'cafeWorld.sdf'))

    map_arg = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(
            pkg_cafe_robot, 'maps', 'cafe_map.yaml'))

    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(
            pkg_cafe_robot, 'config', 'nav2_params.yaml'))

    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Launch RViz2')

    x_arg   = DeclareLaunchArgument('x',   default_value='0.0')
    y_arg   = DeclareLaunchArgument('y',   default_value='-4.0')
    z_arg   = DeclareLaunchArgument('z',   default_value='0.05')
    yaw_arg = DeclareLaunchArgument('yaw', default_value='1.5708')

    use_sim_time = LaunchConfiguration('use_sim_time')
    world        = LaunchConfiguration('world')
    x_pose       = LaunchConfiguration('x')
    y_pose       = LaunchConfiguration('y')
    z_pose       = LaunchConfiguration('z')
    yaw_pose     = LaunchConfiguration('yaw')

    # ─────────────────────────────────────────────────────────────────────────
    #  BLOCK 1 — GZ Sim  (t = 0s)
    # ─────────────────────────────────────────────────────────────────────────
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': ['-r -v 3 ', world],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    # ─────────────────────────────────────────────────────────────────────────
    #  BLOCK 2 — Clock bridge  (t = 1s)
    #  Must start BEFORE robot_state_publisher so RSP gets sim time
    # ─────────────────────────────────────────────────────────────────────────
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        parameters=[{'use_sim_time': False}],
    )

    # ─────────────────────────────────────────────────────────────────────────
    #  BLOCK 3 — Robot state publisher  (t = 2.5s)
    # ─────────────────────────────────────────────────────────────────────────
    urdf_path = os.path.join(pkg_cafe_robot, 'urdf', 'robot.urdf')
    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_description': robot_description,
        }],
    )

    # ─────────────────────────────────────────────────────────────────────────
    #  BLOCK 4 — Spawn robot  (t = 3.5s)
    # ─────────────────────────────────────────────────────────────────────────
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_cafe_robot',
        output='screen',
        arguments=[
            '-name',  'cafe_robot',
            '-topic', '/robot_description',
            '-x', x_pose, '-y', y_pose,
            '-z', z_pose, '-Y', yaw_pose,
        ],
    )

    # ─────────────────────────────────────────────────────────────────────────
    #  BLOCK 5 — ROS-GZ bridges  (t = 4.5s)
    # ─────────────────────────────────────────────────────────────────────────
    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/model/cafe_robot/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        ],
        parameters=[{'use_sim_time': True}],
        remappings=[('/model/cafe_robot/odometry', '/odom')],
    )

    joint_state_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='joint_state_bridge',
        output='screen',
        arguments=[
            '/world/cafe_world/model/cafe_robot/joint_state'
            '@sensor_msgs/msg/JointState[gz.msgs.Model',
        ],
        remappings=[
            ('/world/cafe_world/model/cafe_robot/joint_state', '/joint_states'),
        ],
        parameters=[{'use_sim_time': True}],
    )

    odom_tf_broadcaster = Node(
        package='cafe_robot',
        executable='odom_tf_broadcaster',
        name='odom_tf_broadcaster',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # ─────────────────────────────────────────────────────────────────────────
    #  BLOCK 6 — Nav2  (t = 6s)
    #  Delayed to ensure robot is spawned and bridges are up first
    # ─────────────────────────────────────────────────────────────────────────
    bt_xml = os.path.join(
        pkg_cafe_robot, 'behavior_trees', 'navigate_to_pose.xml')

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map':                        LaunchConfiguration('map'),
            'use_sim_time':               use_sim_time,
            'params_file':                LaunchConfiguration('params_file'),
            'default_nav_to_pose_bt_xml': bt_xml,
        }.items(),
    )

    # ─────────────────────────────────────────────────────────────────────────
    #  BLOCK 7 — Set initial pose for AMCL  (t = 12s)
    #  Delayed until Nav2 is fully active
    # ─────────────────────────────────────────────────────────────────────────
    set_initial_pose = Node(
        package='cafe_robot',
        executable='set_initial_pose',
        name='set_initial_pose',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # ─────────────────────────────────────────────────────────────────────────
    #  BLOCK 8 — RViz2  (t = 8s)
    # ─────────────────────────────────────────────────────────────────────────
    rviz_config = os.path.join(
        pkg_nav2_bringup, 'rviz', 'nav2_default_view.rviz')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    # ─────────────────────────────────────────────────────────────────────────
    #  Startup sequence with staggered delays
    # ─────────────────────────────────────────────────────────────────────────
    return LaunchDescription([
        # Environment
        set_ign_resource,
        set_gz_resource,

        # Arguments
        use_sim_time_arg,
        world_arg, map_arg, params_arg,
        rviz_arg,
        x_arg, y_arg, z_arg, yaw_arg,

        # t=0   Gazebo starts
        gz_sim,

        # t=1   Clock bridge → RSP gets sim time from the start
        TimerAction(period=1.0,  actions=[clock_bridge]),

        # t=2.5 RSP starts with sim time already flowing
        TimerAction(period=2.5,  actions=[robot_state_publisher]),

        # t=3.5 Spawn robot
        TimerAction(period=3.5,  actions=[spawn_robot]),

        # t=4.5 All bridges + odom TF
        TimerAction(period=4.5,  actions=[
            ros_gz_bridge,
            joint_state_bridge,
            odom_tf_broadcaster,
        ]),

        # t=6   Nav2 bringup
        TimerAction(period=6.0,  actions=[nav2]),

        # t=8   RViz
        TimerAction(period=8.0,  actions=[rviz]),

        # t=12  Set initial pose (Nav2 needs ~6s to fully activate)
        TimerAction(period=12.0, actions=[set_initial_pose]),
    ])