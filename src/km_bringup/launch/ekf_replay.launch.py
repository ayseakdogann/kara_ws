"""EKF deneme ortamı: yerel EKF + karşılaştırma node'u. Kayıt ayrı terminalden oynatılır.

  ros2 launch km_bringup ekf_replay.launch.py label:=deneme1
  ros2 run km_bringup replay_bag.sh ~/kara_ws/bags/ekf_dev_2026-10-19
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ekf_yaml = os.path.join(get_package_share_directory('km_bringup'), 'config', 'ekf.yaml')

    ekf_local = Node(
        package='robot_localization', executable='ekf_node', name='ekf_local',
        output='screen', parameters=[ekf_yaml, {'use_sim_time': True}])

    compare = Node(
        package='km_bringup', executable='ekf_compare.py', name='ekf_compare',
        output='screen',
        parameters=[{'use_sim_time': True, 'label': LaunchConfiguration('label')}])

    return LaunchDescription([
        DeclareLaunchArgument('label', default_value='deneme',
                              description='Sonuç tablosunda görünecek deneme adı'),
        ekf_local, compare])
