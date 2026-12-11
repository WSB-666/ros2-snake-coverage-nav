"""Saved-map coverage with original sensor times and no duplicate TF relays."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml

HERE = Path(__file__).resolve().parent
TOOLS = HERE.parent


def nodes(context):
    robot = Path(LaunchConfiguration('robot_root').perform(context)).expanduser()
    vendor = robot / 'mircoros_v2/src/microros_v2_bringup'
    model_share = Path(get_package_share_directory('robot_description'))
    model = model_share / 'urdf/microros_v2.urdf.xacro'
    if not model.is_file():
        raise RuntimeError('未找到实车 URDF；请最后加载厂家工作区的 install/local_setup.bash')
    motion = LaunchConfiguration('motion').perform(context).lower() == 'true'
    output = '/cmd_vel' if motion else '/coverage/test_cmd_vel'
    # The motor output is disconnected by default. This is also used for live diagnostics.
    params = RewrittenYaml(
        source_file=str(HERE / 'nav2.yaml'),
        param_rewrites={
            'cmd_vel_out_topic': output,
        },
        convert_types=True,
    )
    description = ParameterValue(Command(['xacro ', str(model), ' camera_type:=ptz']), value_type=str)
    navigation = IfCondition(LaunchConfiguration('navigation'))
    nav_nodes = ['controller_server', 'planner_server', 'smoother_server',
                 'behavior_server', 'bt_navigator', 'velocity_smoother', 'collision_monitor']
    actions = [
        # The guard rejects stale/bad timestamps; it never assigns a new acquisition time.
        ExecuteProcess(cmd=['/usr/bin/python3', str(TOOLS / 'sensor_time_guard.py')], output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description, 'use_sim_time': False}], output='screen'),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             parameters=[{'source_list': ['/ptz_status'], 'use_sim_time': False}], output='screen'),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             parameters=[str(vendor / 'config/ekf.yaml'), {
                 'use_sim_time': False, 'publish_tf': True,
                 # Predict the filter state using measured velocity, instead of restamping an old pose.
                 'predict_to_current_time': True, 'transform_time_offset': 0.0,
             }],
             remappings=[('/odometry/filtered', '/odom'),
                         ('/odom_raw', '/mapping/odom_raw'), ('/imu', '/mapping/imu')], output='screen'),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{'yaml_filename': LaunchConfiguration('map'), 'use_sim_time': False}], output='screen'),
        Node(package='nav2_amcl', executable='amcl', name='amcl', parameters=[params], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', parameters=[{
                 'autostart': True, 'use_sim_time': False, 'node_names': ['map_server', 'amcl'],
             }], output='screen'),
    ]
    for package, executable, name, remappings in [
        ('nav2_controller', 'controller_server', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
        ('nav2_planner', 'planner_server', 'planner_server', []),
        ('nav2_smoother', 'smoother_server', 'smoother_server', []),
        ('nav2_behaviors', 'behavior_server', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
        ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator', []),
        ('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
        ('nav2_collision_monitor', 'collision_monitor', 'collision_monitor', []),
    ]:
        actions.append(Node(package=package, executable=executable, name=name,
                            parameters=[params], remappings=remappings,
                            condition=navigation, output='screen'))
    actions.extend([
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', parameters=[{
                 'autostart': True, 'use_sim_time': False, 'node_names': nav_nodes,
             }], condition=navigation, output='screen'),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', str(Path(get_package_share_directory('nav2_bringup')) / 'rviz/nav2_default_view.rviz')],
             parameters=[{'use_sim_time': False}], condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ])
    print(f'覆盖速度输出：{output}；定位后才可请求路线。')
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_root', default_value=str(Path.home() / 'data/ros2/MicroROS_V2')),
        DeclareLaunchArgument('map', default_value=str(Path.home() / 'data/ros2/MicroROS_V2/real_robot/maps/enclosed_gmapping_20261204.yaml')),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('navigation', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('motion', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=nodes),
    ])
