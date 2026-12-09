# Starts the knee and the controller together:
#   ros2 launch exo_sim exo_sim.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='exo_sim', executable='knee_node', output='screen'),
        Node(package='exo_sim', executable='controller_node', output='screen'),
    ])
