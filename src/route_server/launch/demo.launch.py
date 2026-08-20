from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('route_server')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            share + '/launch/route_server.launch.py')),
        Node(
            package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', share + '/rviz/route_server.rviz'],
        ),
    ])
