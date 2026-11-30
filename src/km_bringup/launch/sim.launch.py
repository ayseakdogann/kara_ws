import os
import re

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SIM_TIME = {'use_sim_time': True}   # bütün node'lar Gazebo saatini kullanır


def with_lidar(given_xacro, lidar_xacro):
    """Verilen araç dosyasının metninde sonar bloğunu (corner_sonar makrosu + 6 çağrı) LiDAR
    include'u ile değiştirir. Dosya diskte DEĞİŞMEZ; araç modeli depoda paylaşılmadığı için
    LiDAR'lı araç her açılışta bellekte üretilir."""
    text = open(given_xacro, encoding='utf-8').read()
    start = text.find('<xacro:macro name="corner_sonar"')
    calls = [m.end() for m in re.finditer(r'<xacro:corner_sonar\b[^>]*/>', text)]
    if start < 0 or len(calls) != 6:
        macro = 'var' if start >= 0 else 'yok'
        raise RuntimeError(f'{given_xacro}: sonar bloğu beklenen biçimde değil '
                           f'(makro {macro}, {len(calls)} çağrı, 6 bekleniyor)')
    return text[:start] + f'<xacro:include filename="{lidar_xacro}"/>' + text[calls[-1]:]


def robot_state_publisher(context, given_xacro, lidar_xacro, controllers_yaml):
    """xacro'yu launch argümanları belli olduktan SONRA işle (lidar:=true/false araç seçer)."""
    lidar = LaunchConfiguration('lidar').perform(context).lower() == 'true'
    mappings = {'controllers_yaml': controllers_yaml}
    if lidar:
        doc = xacro.parse(with_lidar(given_xacro, lidar_xacro))
        xacro.process_doc(doc, mappings=mappings)
    else:
        doc = xacro.process_file(given_xacro, mappings=mappings)
    # Verilen dosya değişmez, sadece çıktı temizlenir: gazebo_ros2_control URDF'yi YAML
    # parametresi olarak okuyor ve yorum satırlarındaki ': ' gibi karakterlerde patlıyor.
    robot_description = re.sub(r'<!--.*?-->', '', doc.toxml(), flags=re.DOTALL)
    return [Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, **SIM_TIME}])]


def generate_launch_description():
    base_share = get_package_share_directory('karamuhafiz_base')
    bringup_share = get_package_share_directory('km_bringup')
    gazebo_share = get_package_share_directory('gazebo_ros')

    def config(name):
        return os.path.join(bringup_share, 'config', name)

    # lidar:=true  -> verilen araç, sonarlar yerine km_description'daki 3D LiDAR (izinli)
    # lidar:=false -> verilen araç, olduğu gibi (sonarlı, LiDAR'sız)
    given_xacro = os.path.join(base_share, 'urdf', 'karamuhafiz.urdf.xacro')
    lidar_xacro = os.path.join(get_package_share_directory('km_description'), 'urdf',
                               'lidar.urdf.xacro')
    world_file = os.path.join(base_share, 'worlds', 'teknofest_parkur.world')
    controllers_yaml = config('controllers.yaml')

    # Gazebo, world icindeki model://karamuhafiz_base/... yolunu bu klasorde arar.
    models_dir = os.path.dirname(base_share)
    old = os.environ.get('GAZEBO_MODEL_PATH', '')
    set_model_path = SetEnvironmentVariable(
        'GAZEBO_MODEL_PATH', models_dir + (os.pathsep + old if old else ''))

    # Baslangic pozu kodun icine gomulmez, launch argumani olur.
    spawn_defaults = {'x': '2.0', 'y': '-0.5', 'z': '0.05', 'yaw': '3.14159'}
    declared = [DeclareLaunchArgument(k, default_value=v)
                for k, v in spawn_defaults.items()]
    declared.append(DeclareLaunchArgument(
        'panel', default_value='true', description='Sürüş panelini aç (otonom koşuda false)'))
    declared.append(DeclareLaunchArgument(
        'lidar', default_value='true',
        description='true: sonar yerine LiDAR; false: araç verildiği hâliyle'))
    declared.append(DeclareLaunchArgument(
        'waypoints', default_value=config('waypoints.yaml'),
        description='Otonomi rotası (map = Gazebo dünya koordinatları)'))
    declared.append(DeclareLaunchArgument(
        'gui', default_value='true', description='Gazebo penceresini aç (false: sadece fizik)'))

    rsp = OpaqueFunction(function=robot_state_publisher,
                         args=[given_xacro, lidar_xacro, controllers_yaml])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, 'launch', 'gazebo.launch.py')),
        # params_file: /clock 100 Hz (varsayılan 10 Hz sim saatli timer'ları yavaşlatıyordu)
        launch_arguments={'world': world_file, 'verbose': 'true',
                          'params_file': config('gazebo_params.yaml'),
                          'gui': LaunchConfiguration('gui')}.items())

    spawn = Node(
        package='gazebo_ros', executable='spawn_entity.py', output='screen',
        arguments=['-topic', 'robot_description', '-entity', 'karamuhafiz',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw')])

    joint_state_broadcaster = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster',
                   '--controller-manager', '/controller_manager'])

    ackermann_controller = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['ackermann_steering_controller',
                   '--controller-manager', '/controller_manager'])

    # Güvenlik kapısı: controller'ın girişine SADECE bu node yazar.
    safety = Node(
        package='km_safety', executable='safety_node', name='safety_node', output='screen',
        parameters=[config('safety.yaml'), {
            **SIM_TIME,
            # LiDAR'sız araçta /scan yok -> çarpışma koruması kapalı
            'collision_enabled': ParameterValue(LaunchConfiguration('lidar'), value_type=bool)}],
        remappings=[('cmd_vel_out', '/ackermann_steering_controller/reference')])

    # Lokalizasyon (iki EKF + gps_to_map): tanımlar localization.launch.py'de (TEK yer)
    localization = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(bringup_share, 'launch', 'localization.launch.py')))

    # Algı: 3D LiDAR -> zemin ayırma -> /scan (sadece LiDAR'lı araçta)
    ground_filter = Node(
        package='km_perception', executable='ground_filter', name='ground_filter',
        output='screen', parameters=[config('perception.yaml'), SIM_TIME],
        condition=IfCondition(LaunchConfiguration('lidar')))

    # Otonomi: rota takibi -> /cmd_vel_auto (safety_node AUTO modda dinler). BEKLE'de başlar.
    path_follower = Node(
        package='km_autonomy', executable='path_follower', name='path_follower',
        output='screen',
        parameters=[config('autonomy.yaml'),
                    {**SIM_TIME, 'waypoints_file': LaunchConfiguration('waypoints')}])

    # Sürüş paneli: sadece /cmd_vel_manual'a yazar, controller'a doğrudan erişimi yok.
    panel = Node(
        package='km_teleop', executable='drive_panel', name='teleop_panel', output='screen',
        parameters=[config('teleop.yaml'), SIM_TIME],
        condition=IfCondition(LaunchConfiguration('panel')))

    # Sırayla: araç doğar -> joint_state_broadcaster -> ackermann controller
    start_jsb = RegisterEventHandler(
        OnProcessExit(target_action=spawn, on_exit=[joint_state_broadcaster]))
    start_ackermann = RegisterEventHandler(
        OnProcessExit(target_action=joint_state_broadcaster,
                      on_exit=[ackermann_controller]))

    return LaunchDescription(
        [set_model_path, *declared, rsp, gazebo, spawn, start_jsb, start_ackermann,
         safety, panel, localization, ground_filter, path_follower])
