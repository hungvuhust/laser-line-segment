from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
import os
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory('laserline'),
        'config',
        'params.yaml'
    )

    # Khai báo node
    laserline_node = Node(
        package='laserline',
        executable='laserline',
        name='laserline',
        parameters=[params_file]
    )

    # Tạo launch description
    return LaunchDescription([
        laserline_node
    ])
