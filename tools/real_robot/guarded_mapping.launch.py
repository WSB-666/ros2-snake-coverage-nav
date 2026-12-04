"""Diagnostic mapping trial: timestamp guard, loop closure disabled. No motion commands."""
from pathlib import Path
import sys
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

TOOLS = Path(__file__).resolve().parent
ROOT = Path('/home/wsb/data/ros2/MicroROS_V2/real_robot')
VENDOR = ROOT.parent / 'mircoros_v2/src/microros_v2_bringup'

def generate_launch_description():
    parameters = yaml.safe_load((ROOT / 'slam.yaml').read_text())
    parameters['slam_toolbox']['ros__parameters'].update(
        scan_topic='/mapping/scan', scan_queue_size=10, throttle_scans=2,
        do_loop_closing=False)
    config = tempfile.NamedTemporaryFile(mode='w', prefix='slam_guarded_', suffix='.yaml', delete=False)
    with config:
        yaml.safe_dump(parameters, config, sort_keys=False)
    model = Path(get_package_share_directory('robot_description')) / 'urdf/microros_v2.urdf.xacro'
    description = ParameterValue(Command(['xacro ', str(model), ' camera_type:=ptz']), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        ExecuteProcess(cmd=[sys.executable, str(TOOLS / 'sensor_time_guard.py')], output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description, 'use_sim_time': False}], output='screen'),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             parameters=[{'source_list': ['/ptz_status'], 'use_sim_time': False}], output='screen'),
        ExecuteProcess(cmd=[sys.executable, str(ROOT / 'ptz_joint_states.py')], output='screen'),
        ExecuteProcess(cmd=[sys.executable, str(ROOT / 'mapping_visuals.py')], output='screen'),
        ExecuteProcess(cmd=[sys.executable, str(ROOT / 'live_obstacle_visuals.py')], output='screen'),
        ExecuteProcess(cmd=[sys.executable, str(ROOT / 'map_outline_visuals.py')], output='screen'),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             parameters=[str(VENDOR / 'config/ekf.yaml'), {'use_sim_time': False}],
             remappings=[('/odometry/filtered', '/odom'), ('/odom_raw', '/mapping/odom_raw'), ('/imu', '/mapping/imu')], output='screen'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
            Path(get_package_share_directory('slam_toolbox')) / 'launch/online_async_launch.py')),
            launch_arguments={'use_sim_time': 'false', 'autostart': 'true',
                              'slam_params_file': config.name}.items()),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', str(ROOT / 'mapping.rviz'), '-geometry', '1380x880+25+65'],
             parameters=[{'use_sim_time': False}],
             condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ])
