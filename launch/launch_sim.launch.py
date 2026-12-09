import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('startover_empty')
    gz_share = get_package_share_directory('ros_gz_sim')
    tb3_share = get_package_share_directory('turtlebot3_gazebo')
    headless = LaunchConfiguration('headless')
    world = os.path.join(share, 'worlds', 'delivery.world')

    def include(path, **args):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                        launch_arguments=args.items())

    def node(executable):
        return Node(package='startover_empty', executable=executable, output='screen',
                    emulate_tty=True, parameters=[{'use_sim_time': True}])

    flags = PythonExpression(["'-r -s --headless-rendering ' if '", headless,
                              "' == 'true' else '-r '"])
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(tb3_share, 'models')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gz_share, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': [flags, world]}.items()),
        include(os.path.join(share, 'launch', 'rsp.launch.py'), use_sim_time='true'),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-file', os.path.join(share, 'models', 'turtlebot3_burger', 'model.sdf'),
                        '-name', 'turtlebot3_burger', '-z', '0.05']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=['--ros-args', '-p', 'config_file:=' + os.path.join(
                 share, 'config', 'turtlebot3_burger_bridge.yaml')]),
        # robot spawns at the map origin, and simulated odometry is accurate
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
             parameters=[{'use_sim_time': True}]),
        Node(package='rviz2', executable='rviz2', condition=UnlessCondition(headless),
             arguments=['-d', os.path.join(share, 'config', 'view_bot.rviz')],
             parameters=[{'use_sim_time': True}]),
        node('cmd_vel_filter_node'),
        node('situation_node'),
        node('ontology_node'),
        TimerAction(period=3.0, actions=[
            include(os.path.join(share, 'launch', 'navigation.launch.py'))]),
    ])
