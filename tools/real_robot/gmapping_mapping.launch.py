"""Gmapping mapping trial with guarded sensor inputs. No motion commands."""
from pathlib import Path
import sys
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

TOOLS = Path(__file__).resolve().parent
ROOT = Path('/home/wsb/data/ros2/MicroROS_V2/real_robot')
VENDOR = ROOT.parent / 'mircoros_v2/src/microros_v2_bringup'

def generate_launch_description():
    parameters = yaml.safe_load((VENDOR / 'config/slam_gmapping.yaml').read_text())
    gmapping = parameters['/slam_gmapping']['ros__parameters']
    gmapping.update(throttle_scans=2, base_frame='base_footprint',
                    maxRange=8.0, maxUrange=4.0, delta=0.05)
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
        Node(package='slam_gmapping', executable='slam_gmapping', name='slam_gmapping',
             parameters=[gmapping], remappings=[('scan', '/mapping/scan')], output='screen'),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', str(ROOT / 'mapping.rviz'), '-geometry', '1380x880+25+65'],
             parameters=[{'use_sim_time': False}],
             condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ])
