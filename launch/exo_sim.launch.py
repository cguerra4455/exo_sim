# Starts the knee, the runner's muscles and the exo controller together,
# with settings from config/params.yaml. Optional arguments:
#   ros2 launch exo_sim exo_sim.launch.py                          (2.5 m/s, settings file)
#   ros2 launch exo_sim exo_sim.launch.py speed:=4.5               (runner 022 at 4.5 m/s)
#   ros2 launch exo_sim exo_sim.launch.py speed:=3.5 assist_ratio:=0.15
#   ros2 launch exo_sim exo_sim.launch.py sim:=gazebo              (the leg in Gazebo)
# Arguments override the settings file for this run only; no rebuild needed.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Knee-angle column and stride time for each treadmill speed in Fukuchi et al. (2017).
# Stride time = 60 / mean cadence (80.82, 85.68 and 91.74 strides/min).
SPEEDS = {
    '2.5': ('RkneeAngZ25', 0.742),
    '3.5': ('RkneeAngZ35', 0.700),
    '4.5': ('RkneeAngZ45', 0.654),
}

# Gazebo topic names come from the world file (world "exo_world", model "leg", joint "knee").
GZ_STATE = '/world/exo_world/model/leg/joint_state'
GZ_CMD = '/model/leg/joint/knee/cmd_force'


def knee_nodes(share, params, sim):
    """The simulated knee: our own knee_node, or Gazebo plus a bridge and an adapter."""
    if sim == 'simple':
        return [Node(package='exo_sim', executable='knee_node', output='screen',
                     parameters=[params])]
    world = os.path.join(share, 'worlds', 'knee_leg.sdf')
    gz_launch = os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch),
            launch_arguments={'gz_args': '-r ' + world, 'on_exit_shutdown': 'true'}.items()),
        # Bridge: Gazebo joint state -> ROS (the "[" direction), ROS torque -> Gazebo ("]").
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=[GZ_STATE + '@sensor_msgs/msg/JointState[gz.msgs.Model',
                        GZ_CMD + '@std_msgs/msg/Float64]gz.msgs.Double'],
             remappings=[(GZ_STATE, '/gz/joint_states'), (GZ_CMD, '/gz/knee_cmd')]),
        Node(package='exo_sim', executable='gz_knee_node', output='screen'),
    ]


def launch_setup(context):
    share = get_package_share_directory('exo_sim')
    params = os.path.join(share, 'config', 'params.yaml')

    speed = LaunchConfiguration('speed').perform(context)
    if speed not in SPEEDS:
        raise RuntimeError('speed must be one of ' + ', '.join(SPEEDS))
    sim = LaunchConfiguration('sim').perform(context)
    if sim not in ('simple', 'gazebo'):
        raise RuntimeError('sim must be simple or gazebo')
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
    return knee_nodes(share, params, sim) + [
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
        DeclareLaunchArgument('sim', default_value='simple',
                              description='knee simulation: simple (knee_node) or gazebo'),
        OpaqueFunction(function=launch_setup),
    ])
