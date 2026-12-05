"""Launch the HW2 planner with config/planner_params.yaml; the seed is a launch argument:

    ros2 launch hw02_planner planner.launch.py seed:=1
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('hw02_planner'),
                          'config', 'planner_params.yaml')
    seed_arg = DeclareLaunchArgument('seed', default_value='0',
                                     description='Random seed for PRM sampling.')
    planner = Node(
        package='hw02_planner',
        executable='planner',
        name='hw02_planner',
        output='screen',
        parameters=[params, {'seed': LaunchConfiguration('seed')}],
    )
    return LaunchDescription([seed_arg, planner])
