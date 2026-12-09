# Starts the knee, the runner's muscles and the exo controller together,
# with settings from config/params.yaml. Optional arguments:
#   ros2 launch exo_sim exo_sim.launch.py                          (2.5 m/s, settings file)
#   ros2 launch exo_sim exo_sim.launch.py speed:=4.5               (runner 022 at 4.5 m/s)
#   ros2 launch exo_sim exo_sim.launch.py speed:=3.5 assist_ratio:=0.15
# Arguments override the settings file for this run only; no rebuild needed.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Knee-angle column and stride time for each treadmill speed in Fukuchi et al. (2017).
# Stride time = 60 / mean cadence (80.82, 85.68 and 91.74 strides/min).
SPEEDS = {
    '2.5': ('RkneeAngZ25', 0.742),
    '3.5': ('RkneeAngZ35', 0.700),
    '4.5': ('RkneeAngZ45', 0.654),
}


def launch_setup(context):
    share = get_package_share_directory('exo_sim')
    params = os.path.join(share, 'config', 'params.yaml')

    speed = LaunchConfiguration('speed').perform(context)
    if speed not in SPEEDS:
        raise RuntimeError('speed must be one of ' + ', '.join(SPEEDS))
    column, stride_time = SPEEDS[speed]
    overrides = {
        'data_file': os.path.join(share, 'data', 'RBDS022processed.txt'),
        'data_column': column,
        'stride_time': stride_time,
    }
    assist = LaunchConfiguration('assist_ratio').perform(context)
    if assist:
        overrides['assist_ratio'] = float(assist)

    # Later entries in "parameters" win, so the overrides beat the settings file.
    return [
        Node(package='exo_sim', executable='knee_node', output='screen',
             parameters=[params]),
        Node(package='exo_sim', executable='runner_node', output='screen',
             parameters=[params, overrides]),
        Node(package='exo_sim', executable='controller_node', output='screen',
             parameters=[params, overrides]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('speed', default_value='2.5',
                              description='running speed in m/s: 2.5, 3.5 or 4.5'),
        DeclareLaunchArgument('assist_ratio', default_value='',
                              description='exo share of the needed torque (default: settings file)'),
        OpaqueFunction(function=launch_setup),
    ])
