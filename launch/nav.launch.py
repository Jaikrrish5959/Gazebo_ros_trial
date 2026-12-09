"""Nav2 on a saved map, for the real TurtleBot3 Burger.
Usage: ros2 launch launch/nav.launch.py map:=/abs/path/maps/my_map.yaml
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory

HERE = os.path.dirname(os.path.realpath(__file__))


def generate_launch_description():
    bringup = os.path.join(get_package_share_directory('nav2_bringup'),
                           'launch', 'bringup_launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(HERE, '..', 'maps', 'my_map.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': os.path.join(HERE, '..', 'config', 'nav2.yaml'),
                'use_sim_time': 'false',
            }.items()),
    ])
