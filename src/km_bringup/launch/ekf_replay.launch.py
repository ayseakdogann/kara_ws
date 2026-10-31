"""EKF deneme ortamı: lokalizasyon (localization.launch.py) + karşılaştırma node'u.

Kayıt ayrı terminalden oynatılır:
  ros2 launch km_bringup ekf_replay.launch.py label:=deneme1
  ros2 run km_bringup replay_bag.sh ~/kara_ws/bags/ekf_dev_2026-10-19
global:=false ile sadece yerel EKF çalışır.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('km_bringup'), 'launch')

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'localization.launch.py')),
        launch_arguments={'global_ekf': LaunchConfiguration('global')}.items())

    compare = Node(
        package='km_bringup', executable='ekf_compare.py', name='ekf_compare',
        output='screen',
        parameters=[{'use_sim_time': True, 'label': LaunchConfiguration('label')}])

    return LaunchDescription([
        DeclareLaunchArgument('label', default_value='deneme',
                              description='Sonuç tablosunda görünecek deneme adı'),
        DeclareLaunchArgument('global', default_value='true',
                              description='gps_to_map + global EKF de çalışsın mı'),
        localization, compare])
