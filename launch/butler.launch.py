from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_dir = get_package_share_directory('cafe_robot')
    params_file = os.path.join(pkg_dir, 'config', 'butler_params.yaml')

    return LaunchDescription([
        Node(
            package='cafe_robot',
            executable='butler_node',
            name='butler_node',
            output='screen',
            parameters=[params_file]
        )
    ])
