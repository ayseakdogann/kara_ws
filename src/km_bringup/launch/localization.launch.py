"""Lokalizasyon (REP-105): map -> odom -> base_footprint. sim.launch.py ve ekf_replay.launch.py
bu dosyayı içe alır; node tanımları TEK yerde.

  ekf_local : odom + IMU          -> odom -> base_footprint, /odometry/filtered (pürüzsüz)
  gps_to_map: GPS -> map'te metre -> /odometry/gps (map = Gazebo dünyası)
  ekf_global: odom + IMU + GPS    -> map -> odom, /odometry/global (kaymaz)

global_ekf:=false ile sadece ekf_local çalışır.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ekf_yaml = os.path.join(get_package_share_directory('km_bringup'), 'config', 'ekf.yaml')
    params = [ekf_yaml, {'use_sim_time': True}]
    with_global = IfCondition(LaunchConfiguration('global_ekf'))

    return LaunchDescription([
        DeclareLaunchArgument('global_ekf', default_value='true',
                              description='gps_to_map + ekf_global de çalışsın mı'),
        Node(package='robot_localization', executable='ekf_node', name='ekf_local',
             output='screen', parameters=params),
        Node(package='km_localization', executable='gps_to_map', name='gps_to_map',
             output='screen', parameters=params, condition=with_global),
        Node(package='robot_localization', executable='ekf_node', name='ekf_global',
             output='screen', parameters=params,
             remappings=[('odometry/filtered', '/odometry/global')], condition=with_global),
    ])
