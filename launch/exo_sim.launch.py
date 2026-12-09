# Starts the knee, the runner's muscles and the exo controller together,
# with settings from config/params.yaml:
#   ros2 launch exo_sim exo_sim.launch.py
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('exo_sim')
    params = os.path.join(share, 'config', 'params.yaml')
    data_file = os.path.join(share, 'data', 'RBDS022processed.txt')
    return LaunchDescription([
        Node(package='exo_sim', executable='knee_node', output='screen',
             parameters=[params]),
        Node(package='exo_sim', executable='runner_node', output='screen',
             parameters=[params, {'data_file': data_file}]),
        Node(package='exo_sim', executable='controller_node', output='screen',
             parameters=[params, {'data_file': data_file}]),
    ])
