from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('max_retries', default_value='1'),
        Node(
            package='route_server',
            executable='route_executor',
            name='route_executor',
            output='screen',
            parameters=[
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
                {'max_retries': ParameterValue(
                    LaunchConfiguration('max_retries'), value_type=int)},
            ],
        ),
    ])
