"""SLAM (slam_toolbox, online async) for the real TurtleBot3 Burger."""
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

HERE = os.path.dirname(os.path.realpath(__file__))


def generate_launch_description():
    slam = os.path.join(get_package_share_directory('slam_toolbox'),
                        'launch', 'online_async_launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam),
            launch_arguments={
                'slam_params_file': os.path.join(HERE, '..', 'config', 'slam.yaml'),
                'use_sim_time': 'false',
            }.items()),
    ])
