# Starts the knee and the controller together, with settings from config/params.yaml:
#   ros2 launch exo_sim exo_sim.launch.py
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('exo_sim'), 'config', 'params.yaml')
    return LaunchDescription([
        Node(package='exo_sim', executable='knee_node', output='screen',
             parameters=[params]),
        Node(package='exo_sim', executable='controller_node', output='screen',
             parameters=[params]),
    ])
