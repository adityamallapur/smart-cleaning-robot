from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    map_file = '/home/aditya/smart_cleaning_ws/maps/arena_map_new.yaml'

    params_file = PathJoinSubstitution([
        FindPackageShare('robot_navigation'),
        'config',
        'nav2_params.yaml'
    ])

    nav2_launch = PathJoinSubstitution([
        FindPackageShare('nav2_bringup'),
        'launch',
        'bringup_launch.py'
    ])

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            launch_arguments={
                'map': map_file,
                'params_file': params_file,
                'use_sim_time': 'False',
                'slam': 'False',
                'use_localization': 'True',
                'use_lifecycle_manager': 'True',
                'autostart': 'True',
                'use_composition': 'False',
                'use_respawn': 'False'
            }.items()
        )
    ])
