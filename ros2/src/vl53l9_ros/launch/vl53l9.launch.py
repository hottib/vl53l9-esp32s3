"""VL53L9 driver + static TFs + (optional) RViz2.

    ros2 launch vl53l9_ros vl53l9.launch.py
    ros2 launch vl53l9_ros vl53l9.launch.py port:=/dev/ttyACM1 rviz:=false
    ros2 launch vl53l9_ros vl53l9.launch.py replay_file:=/path/run.txt
    ros2 launch vl53l9_ros vl53l9.launch.py plane_fit:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('vl53l9_ros')
    params = os.path.join(share, 'config', 'vl53l9.yaml')
    plane_params = os.path.join(share, 'config', 'plane_fit.yaml')
    rviz_cfg = os.path.join(share, 'rviz', 'vl53l9.rviz')

    args = [
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('replay_file', default_value=''),
        DeclareLaunchArgument('params_file', default_value=params),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('plane_fit', default_value='true'),
        DeclareLaunchArgument('plane_params_file', default_value=plane_params),
        DeclareLaunchArgument('parent_frame', default_value='base_link',
                              description='frame the sensor is mounted on'),
    ]

    driver = Node(
        package='vl53l9_ros', executable='vl53l9_node', name='vl53l9', output='screen',
        parameters=[LaunchConfiguration('params_file'),
                    {'port': LaunchConfiguration('port'),
                     'replay_file': LaunchConfiguration('replay_file')}],
    )
    # parent_frame -> vl53l9_link (sensor body, x forward, z up). Edit to the real mounting pose.
    mount_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', name='vl53l9_mount_tf',
        arguments=['--frame-id', LaunchConfiguration('parent_frame'),
                   '--child-frame-id', 'vl53l9_link'],
    )
    # vl53l9_link -> vl53l9_optical_frame (z forward, x right, y down), REP 103/105
    optical_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', name='vl53l9_optical_tf',
        arguments=['--frame-id', 'vl53l9_link', '--child-frame-id', 'vl53l9_optical_frame',
                   '--roll', '-1.5707963', '--pitch', '0', '--yaw', '-1.5707963'],
    )
    plane_names = ('vl53l9_plane_1', 'vl53l9_plane_2')   # node names, also in plane_fit.yaml
    planes = [
        Node(
            package='vl53l9_ros', executable='plane_fit_node', name=name,
            output='screen', parameters=[LaunchConfiguration('plane_params_file')],
            remappings=[('points', '/vl53l9/points')],
            condition=IfCondition(LaunchConfiguration('plane_fit')),
        )
        for name in plane_names
    ]
    stats_window = Node(
        package='vl53l9_ros', executable='stats_window', name='vl53l9_stats_window',
        parameters=[{'stats_topics': [f'/{n}/stats' for n in plane_names],
                     'param_nodes': ['/vl53l9'] + [f'/{n}' for n in plane_names],
                     'pipeline_status_topic': '/vl53l9/pipeline_status'}],
        condition=IfCondition(LaunchConfiguration('plane_fit')),
    )
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', arguments=['-d', rviz_cfg],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )
    return LaunchDescription(args + [driver, mount_tf, optical_tf] + planes + [stats_window, rviz])
