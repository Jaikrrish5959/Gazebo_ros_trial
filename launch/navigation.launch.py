import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetRemap


def generate_launch_description():
    share = get_package_share_directory('startover_empty')
    params = os.path.join(share, 'config', 'nav2_params.yaml')
    sim = {'use_sim_time': True}

    def server(executable, name, **extra):
        return Node(package='nav2_map_server', executable=executable, name=name,
                    output='screen', parameters=[params, {**sim, **extra}])

    return LaunchDescription([
        # lanes (virtual walls) and the restricted-zone keepout mask
        server('map_server', 'map_server',
               yaml_filename=os.path.join(share, 'maps', 'lanes.yaml')),
        server('map_server', 'filter_mask_server',
               yaml_filename=os.path.join(share, 'maps', 'restricted.yaml')),
        server('costmap_filter_info_server', 'costmap_filter_info_server'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_maps', output='screen',
             parameters=[{**sim, 'autostart': True, 'node_names': [
                 'map_server', 'filter_mask_server', 'costmap_filter_info_server']}]),
        # start Nav2 only after the maps are up, so their activation cannot time out
        TimerAction(period=8.0, actions=[GroupAction([
            # Nav2 velocity goes through cmd_vel_filter_node (speed limit)
            SetRemap(src='/cmd_vel', dst='/cmd_vel_nav'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory('nav2_bringup'),
                    'launch', 'navigation_launch.py')),
                launch_arguments={'use_sim_time': 'true', 'params_file': params,
                                  'autostart': 'true'}.items()),
        ])]),
    ])
