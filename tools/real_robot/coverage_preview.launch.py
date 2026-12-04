"""Saved-map localization and snake planning preview; no controller or motion output."""
from pathlib import Path
import sys
import yaml
import os
import cv2
import numpy as np
from PIL import Image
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
    # This entry point previews plans; it starts no controller or velocity relay.
    source = Path(os.environ.get('COVERAGE_MAP', str(ROOT / 'maps/enclosed_cartographer_20261204.yaml')))
    state = ROOT.parent / 'local_state/coverage'
    state.mkdir(parents=True, exist_ok=True)
    metadata = yaml.safe_load(source.read_text())
    pixels = np.asarray(Image.open(source.parent / metadata['image']).convert('L'))
    probability = (255.0 - pixels) / 255.0
    if metadata.get('negate', 0):
        probability = 1.0 - probability
    wall = np.uint8(probability > metadata['occupied_thresh']) * 255
    contours = cv2.findContours(wall, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)[0]
    contour = max(contours, key=cv2.contourArea)
    if cv2.contourArea(contour) < 50:
        raise RuntimeError('No dominant enclosure found; select a work region explicitly')
    box = cv2.boxPoints(cv2.minAreaRect(contour))
    mask = np.zeros(pixels.shape, dtype=np.uint8)
    cv2.fillConvexPoly(mask, np.rint(box).astype(np.int32), 1)
    restricted = pixels.copy()
    restricted[mask == 0] = 205
    Image.fromarray(restricted).save(state / 'coverage_region.pgm')
    region = dict(metadata, image='coverage_region.pgm')
    (state / 'coverage_region.yaml').write_text(yaml.safe_dump(region))
    parameters = yaml.safe_load((TOOLS.parents[1] / 'src/robot_bringup/config/nav2_params.yaml').read_text())
    def real_time(value):
        if isinstance(value, dict):
            for k, v in value.items():
                if k == 'use_sim_time':
                    value[k] = False
                else:
                    real_time(v)
    real_time(parameters)
    amcl = parameters['amcl']['ros__parameters']
    amcl.update(set_initial_pose=False, scan_topic='/mapping/scan',
                laser_min_range=0.12, laser_max_range=8.0, max_beams=120,
                update_min_d=0.05, update_min_a=0.05)
    costmap = parameters['global_costmap']['global_costmap']['ros__parameters']
    costmap.update(robot_radius=0.14, update_frequency=2.0, publish_frequency=1.0)
    costmap['static_layer']['map_topic'] = '/coverage/map'
    costmap['obstacle_layer']['scan']['topic'] = '/mapping/scan'
    costmap['inflation_layer'].update(inflation_radius=0.24)
    planner = parameters['planner_server']['ros__parameters']['GridBased']
    planner.update(line_spacing=0.25, coverage_width=0.25, safety_margin=0.04)
    config = state / 'preview_params.yaml'
    config.write_text(yaml.safe_dump(parameters, sort_keys=False))
    view = yaml.safe_load((ROOT / 'mapping.rviz').read_text())
    manager = view['Visualization Manager']
    for display in manager['Displays']:
        if display.get('Name') == 'Raw map (optional)':
            display['Enabled'] = True
            display['Value'] = True
        if display.get('Name') == 'Raw laser points (optional)':
            display['Enabled'] = True
            display['Value'] = True
            display['Topic']['Value'] = '/mapping/scan'
    manager['Displays'].append({'Class': 'rviz_default_plugins/Path', 'Enabled': True,
        'Name': 'Snake preview', 'Color': '255; 165; 30', 'Line Style': 'Lines',
        'Line Width': 0.015, 'Topic': {'Value': '/coverage/preview',
        'Depth': 1, 'Durability Policy': 'Transient Local', 'Reliability Policy': 'Reliable'}})
    manager['Tools'].append({'Class': 'rviz_default_plugins/SetInitialPose',
        'Topic': {'Value': '/initialpose', 'Reliability Policy': 'Reliable',
                  'Durability Policy': 'Volatile', 'Depth': 5}})
    (state / 'coverage.rviz').write_text(yaml.safe_dump(view))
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
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{'yaml_filename': str(source), 'use_sim_time': False}], output='screen'),
        Node(package='nav2_map_server', executable='map_server', name='coverage_map_server',
             parameters=[{'yaml_filename': str(state / 'coverage_region.yaml'), 'use_sim_time': False}],
             remappings=[('map', '/coverage/map')], output='screen'),
        Node(package='nav2_amcl', executable='amcl', name='amcl',
             parameters=[str(config)], output='screen'),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             parameters=[str(config)], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_coverage',
             parameters=[{'autostart': True, 'use_sim_time': False,
                 'node_names': ['map_server', 'coverage_map_server', 'amcl']}], output='screen'),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', str(state / 'coverage.rviz'), '-geometry', '1380x880+25+65'],
             parameters=[{'use_sim_time': False}],
             condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ])
