import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    pkg_cafe_robot   = get_package_share_directory('cafe_robot')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    map_arg = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(pkg_cafe_robot, 'maps', 'cafe_map.yaml'))

    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg_cafe_robot, 'config', 'nav2_params.yaml'))

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map':          LaunchConfiguration('map'),
            'use_sim_time': use_sim_time,
            'params_file':  LaunchConfiguration('params_file'),
        }.items(),
    )

    # Auto-publish initial pose to AMCL 5 s after Nav2 starts
    # Home position: x=0, y=-4, facing kitchen (+Y direction)
    set_initial_pose = Node(
        package='cafe_robot',
        executable='set_initial_pose',
        name='set_initial_pose',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    delayed_initial_pose = TimerAction(period=5.0, actions=[set_initial_pose])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        map_arg,
        params_arg,
        nav2,
        delayed_initial_pose,
    ])