"""Read-only real robot display; requires an existing map/odom/TF/scan stack."""
from pathlib import Path
import sys
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parent


def generate_launch_description():
    return LaunchDescription([
        ExecuteProcess(cmd=[sys.executable, str(ROOT / 'mapping_visuals.py')], output='screen'),
        ExecuteProcess(cmd=[sys.executable, str(ROOT / 'live_obstacle_visuals.py')], output='screen'),
        ExecuteProcess(cmd=[sys.executable, str(ROOT / 'map_outline_visuals.py')], output='screen'),
        Node(package='rviz2', executable='rviz2', name='real_robot_rviz',
             arguments=['-d', str(ROOT / 'mapping.rviz'), '-geometry', '1380x880+25+65'],
             parameters=[{'use_sim_time': False}], output='screen'),
    ])
