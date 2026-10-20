"""EKF deneme ortamı: yerel EKF + gps_to_map + global EKF + karşılaştırma node'u.

Kayıt ayrı terminalden oynatılır:
  ros2 launch km_bringup ekf_replay.launch.py label:=deneme1
  ros2 run km_bringup replay_bag.sh ~/kara_ws/bags/ekf_dev_2026-10-19
global:=false ile sadece yerel EKF çalışır (ekf.yaml'da global bölümler yoksa).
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
    sim_time = {'use_sim_time': True}
    with_global = IfCondition(LaunchConfiguration('global'))

    # Yerel EKF: odom -> base_footprint, çıktı /odometry/filtered
    ekf_local = Node(
        package='robot_localization', executable='ekf_node', name='ekf_local',
        output='screen', parameters=[ekf_yaml, sim_time])

    # Global EKF: map -> odom, çıktı /odometry/global
    ekf_global = Node(
        package='robot_localization', executable='ekf_node', name='ekf_global',
        output='screen', parameters=[ekf_yaml, sim_time],
        remappings=[('odometry/filtered', '/odometry/global')],
        condition=with_global)

    # GPS (enlem/boylam) -> map çerçevesinde metre: /odometry/gps
    # (navsat_transform Gazebo'nun (0,0) GPS orijininde çalışmadı, bkz. gps_to_map.py)
    gps = Node(
        package='km_localization', executable='gps_to_map', name='gps_to_map',
        output='screen', parameters=[ekf_yaml, sim_time],
        remappings=[('gps/fix', '/gps/fix'), ('odometry/gps', '/odometry/gps')],
        condition=with_global)

    compare = Node(
        package='km_bringup', executable='ekf_compare.py', name='ekf_compare',
        output='screen',
        parameters=[{'use_sim_time': True, 'label': LaunchConfiguration('label')}])

    return LaunchDescription([
        DeclareLaunchArgument('label', default_value='deneme',
                              description='Sonuç tablosunda görünecek deneme adı'),
        DeclareLaunchArgument('global', default_value='true',
                              description='gps_to_map + global EKF de çalışsın mı'),
        ekf_local, ekf_global, gps, compare])
