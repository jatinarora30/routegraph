import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, launch_file, arguments=None):
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments=(arguments or {}).items(),
    )


def generate_launch_description():
    share = get_package_share_directory('route_server')
    tb3_nav_share = get_package_share_directory('turtlebot3_navigation2')
    tb3_gazebo_share = get_package_share_directory('turtlebot3_gazebo')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')
    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    map_file = LaunchConfiguration('map')
    nav2_params_file = LaunchConfiguration('nav2_params_file')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='Start the Gazebo graphical client.'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Start RViz.'),
        DeclareLaunchArgument(
            'map', default_value=os.path.join(tb3_nav_share, 'map', 'map.yaml')),
        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=os.path.join(tb3_nav_share, 'param', 'humble', 'burger.yaml')),
        DeclareLaunchArgument(
            'graph_file', default_value=share + '/config/route_graph.yaml'),

        # The dev container is intentionally self-contained. Gazebo Classic
        # otherwise waits on models.gazebosim.org before loading its ROS plugins,
        # so /spawn_entity never becomes available.
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        SetEnvironmentVariable(
            'GAZEBO_MODEL_PATH',
            os.pathsep.join([
                '/usr/share/gazebo-11/models',
                os.path.join(tb3_gazebo_share, 'models'),
                '/opt/ros/humble/share',
            ])),
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),

        # TurtleBot3 Humble's turtlebot3_world.launch.py always starts gzclient
        # and does not declare a gui argument. Include its components directly
        # so headless operation works reliably in a dev container.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros_share, 'launch', 'gzserver.launch.py')),
            launch_arguments={'world': os.path.join(
                tb3_gazebo_share, 'worlds', 'turtlebot3_world.world')}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros_share, 'launch', 'gzclient.launch.py')),
            condition=IfCondition(gui),
        ),
        include('turtlebot3_gazebo', 'robot_state_publisher.launch.py', {
            'use_sim_time': use_sim_time,
        }),
        include('turtlebot3_gazebo', 'spawn_turtlebot3.launch.py', {
            'x_pose': '-2.0',
            'y_pose': '-0.5',
        }),
        include('nav2_bringup', 'bringup_launch.py', {
            'map': map_file,
            'params_file': nav2_params_file,
            'use_sim_time': use_sim_time,
            'autostart': 'true',
            'use_composition': 'False',
        }),
        Node(
            package='route_server', executable='route_server', name='route_server',
            output='screen', parameters=[{
                'use_sim_time': use_sim_time,
                'graph_file': LaunchConfiguration('graph_file'),
            }],
        ),
        Node(
            package='route_server', executable='route_executor', name='route_executor',
            output='screen', parameters=[{'use_sim_time': use_sim_time, 'max_retries': 1}],
        ),
        Node(
            package='route_server', executable='initial_pose_publisher',
            name='route_initial_pose_publisher', output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'x': -2.0,
                'y': -0.5,
                'yaw': 0.0,
            }],
        ),
        Node(
            package='rviz2', executable='rviz2', name='route_server_rviz',
            output='screen', parameters=[{'use_sim_time': use_sim_time}],
            arguments=['-d', share + '/rviz/route_server.rviz'],
            condition=IfCondition(rviz),
        ),
    ])
