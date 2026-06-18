from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    return LaunchDescription([
        Node(
            package="smb_highlevel_controller",
            executable="smb_highlevel_controller",
            name='smb_highlevel_controller',
            output='screen',
            parameters=[PathJoinSubstitution([
                    FindPackageShare('smb_highlevel_controller'),
                    {"use_sim_time": True},
                    'config',
                    'param.yaml'
            ])],
        )
    ])