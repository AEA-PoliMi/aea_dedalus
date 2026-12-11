"""pp_controller with the parameters in config/pp_params.yaml.

ros2 launch dedalus_control control.launch.py controller:=stanley
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('dedalus_control'), 'config', 'pp_params.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='pure_pursuit',
                              description='pure_pursuit | stanley | lqr | mpc'),
        DeclareLaunchArgument('odom_topic', default_value='/estimation/odom'),
        DeclareLaunchArgument('wheelbase', default_value='3.005'),
        DeclareLaunchArgument('rear_axle_offset', default_value='0.0',
                              description='0 if odometry is at the rear axle (base_link)'),
        Node(package='dedalus_control', executable='pp_controller', name='pp_controller',
             output='screen',
             parameters=[params, {'controller': LaunchConfiguration('controller'),
                                  'odom_topic': LaunchConfiguration('odom_topic'),
                                  'wheelbase': LaunchConfiguration('wheelbase'),
                                  'rear_axle_offset': LaunchConfiguration('rear_axle_offset')}]),
    ])
