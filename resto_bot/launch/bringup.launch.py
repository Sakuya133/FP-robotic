#!/usr/bin/env python3
"""bringup.launch.py - SATU perintah untuk menyalakan robot pelayan di restoran.

    ros2 launch resto_bot bringup.launch.py

Urutan yang dinyalakan:
  1. Gazebo + world restoran + robot resto_waffle (lewat restaurant_world.launch.py,
     yang juga menyalakan robot_state_publisher dan ros_gz_bridge).
  2. Nav2 lengkap (map_server + AMCL + planner + controller) dengan peta restoran
     dan nav2_params.yaml kita.
  3. RViz (opsional) untuk melihat peta, robot, laser, dan jalur.
  4. order_manager (use_nav2:=true) -> siap menerima pesanan di /order.

Contoh argumen:
  ros2 launch resto_bot bringup.launch.py mode:=optimal
  ros2 launch resto_bot bringup.launch.py headless:=true rviz:=false
  # matikan fitur baru kalau bermasalah saat demo:
  ros2 launch resto_bot bringup.launch.py dynamic_insert:=false jarak_nav2:=false

Semua path default memakai get_package_share_directory('resto_bot'), BUKAN path
absolut, supaya jalan di laptop siapa pun setelah `colcon build`.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Robot kita memakai model waffle (resto_waffle). Dipaksa 'waffle' (bukan
    # setdefault) supaya tetap benar walaupun user pernah export burger di terminal.
    os.environ['TURTLEBOT3_MODEL'] = 'waffle'

    resto_bot_dir = get_package_share_directory('resto_bot')
    nav2_dir = get_package_share_directory('nav2_bringup')

    # --- Launch configurations (dibaca saat runtime) ---
    world_file = LaunchConfiguration('world')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    tables_file = LaunchConfiguration('tables_file')
    mode = LaunchConfiguration('mode')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz = LaunchConfiguration('rviz')
    headless = LaunchConfiguration('headless')
    order_delay = LaunchConfiguration('order_delay')
    dynamic_insert = LaunchConfiguration('dynamic_insert')
    jarak_nav2 = LaunchConfiguration('jarak_nav2')
    lambda_umur = LaunchConfiguration('lambda_umur')
    set_initial_pose = LaunchConfiguration('set_initial_pose')

    # =================================================================
    # ARGUMEN (semua punya default; bisa di-override dari CLI)
    # =================================================================
    args = [
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(resto_bot_dir, 'worlds', 'restaurant.sdf'),
            description='File world .sdf untuk Gazebo.'),
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(resto_bot_dir, 'maps', 'restaurant.yaml'),
            description='Peta untuk map_server + AMCL.'),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(resto_bot_dir, 'config', 'nav2_params.yaml'),
            description='Parameter Nav2.'),
        DeclareLaunchArgument(
            'tables_file',
            default_value=os.path.join(resto_bot_dir, 'config', 'tables.yaml'),
            description='Koordinat dapur + meja untuk order_manager.'),
        DeclareLaunchArgument(
            'mode', default_value='fifo',
            description='Urutan layani batch: fifo | optimal.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Pakai jam simulasi (Gazebo /clock).'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Nyalakan RViz atau tidak (true/false).'),
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='Gazebo tanpa GUI (true/false).'),
        DeclareLaunchArgument(
            'order_delay', default_value='10.0',
            description='Jeda (detik) sebelum order_manager dinyalakan.'),
        DeclareLaunchArgument(
            'dynamic_insert', default_value='true',
            description='Sisipkan pesanan baru ke rute yang sedang berjalan (true/false).'),
        DeclareLaunchArgument(
            'jarak_nav2', default_value='true',
            description='Mode optimal pakai panjang jalur Nav2 (false = jarak BFS dari peta).'),
        DeclareLaunchArgument(
            'lambda_umur', default_value='0.5',
            description='Bobot umur pesanan saat sisip (0 = hanya jarak).'),
        DeclareLaunchArgument(
            'set_initial_pose', default_value='true',
            description='false kalau order_manager di-restart saat robot tidak di dapur.'),
    ]

    # =================================================================
    # 1. GAZEBO + world restoran + robot (sekali include saja).
    #    Posisi spawn default (di depan dapur) = titik (0,0) peta, jadi
    #    JANGAN di-override tanpa mengecek ulang config/tables.yaml.
    # =================================================================
    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(resto_bot_dir, 'launch', 'restaurant_world.launch.py')),
        launch_arguments={
            'world': world_file,
            'headless': headless,
            'use_sim_time': use_sim_time,
        }.items())

    # =================================================================
    # 2. NAV2: map_server + AMCL + planner + controller.
    #    autostart=true -> lifecycle langsung aktif tanpa klik manual.
    # =================================================================
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_dir, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_yaml,
            'use_sim_time': use_sim_time,
            'params_file': params_file,
            'autostart': 'true',
        }.items())

    # =================================================================
    # 3. RVIZ (opsional). Config bawaan Nav2 menampilkan peta, robot,
    #    laser scan, costmap, dan jalur global/lokal.
    # =================================================================
    rviz_node = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        arguments=['-d', os.path.join(nav2_dir, 'rviz', 'nav2_default_view.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
        output='screen')

    # KEEPOUT FILTER: Kitchen and counter

    keepout_mask_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='keepout_mask_server',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'yaml_filename': os.path.join(
                resto_bot_dir, 'maps', 'keepout_mask.yaml'),
            'topic_name': 'keepout_filter_mask',
            'frame_id': 'map',
        }]
    )

    keepout_filter_info_server = Node(
        package='nav2_map_server',
        executable='costmap_filter_info_server',
        name='keepout_costmap_filter_info_server',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'type': 0,
            'filter_info_topic': '/keepout_costmap_filter_info',
            'mask_topic': '/keepout_filter_mask',
            'base': 0.0,
            'multiplier': 1.0,
        }]
    )

    # SPEED FILTER: zona pelan di pintu dapur & sekitar meja (maps/speed_mask)
    # type=1 (PERCENT), base=100, multiplier=-1 -> batas kecepatan% = 100 - nilai_mask.
    # Mask putih = 100% (penuh), abu = ~50%. Kalau servernya mati, robot jalan normal.
    speed_mask_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='speed_mask_server',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'yaml_filename': os.path.join(
                resto_bot_dir, 'maps', 'speed_mask.yaml'),
            'topic_name': 'speed_filter_mask',
            'frame_id': 'map',
        }]
    )

    speed_filter_info_server = Node(
        package='nav2_map_server',
        executable='costmap_filter_info_server',
        name='speed_costmap_filter_info_server',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'type': 1,
            'filter_info_topic': '/speed_filter_info',
            'mask_topic': '/speed_filter_mask',
            'base': 100.0,
            'multiplier': -1.0,
        }]
    )

    # satu lifecycle manager untuk kedua filter (keepout + speed)
    keepout_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_filters',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': [
                'keepout_mask_server',
                'keepout_costmap_filter_info_server',
                'speed_mask_server',
                'speed_costmap_filter_info_server',
            ],
        }]
    )

    # =================================================================
    # 4. ORDER_MANAGER (mode Nav2 nyata).
    #    use_nav2:=true -> node ini sendiri memanggil setInitialPose(dapur) +
    #    waitUntilNav2Active(), jadi TIDAK perlu klik "2D Pose Estimate".
    #    TimerAction memberi Gazebo + Nav2 waktu bangun dulu.
    # =================================================================
    order_manager = TimerAction(
        period=order_delay,
        actions=[Node(
            package='resto_bot', executable='order_manager', name='order_manager',
            parameters=[{
                'use_nav2': True,
                'tables_file': tables_file,
                'mode': mode,
                'use_sim_time': use_sim_time,
                'map_file': map_yaml,
                'keepout_file': os.path.join(resto_bot_dir, 'maps', 'keepout_mask.yaml'),
                'dynamic_insert': ParameterValue(dynamic_insert, value_type=bool),
                'jarak_nav2': ParameterValue(jarak_nav2, value_type=bool),
                'lambda_umur': ParameterValue(lambda_umur, value_type=float),
                'set_initial_pose': ParameterValue(set_initial_pose, value_type=bool),
            }],
            output='screen')])

    ld = LaunchDescription()
    for a in args:
        ld.add_action(a)
    ld.add_action(world)
    ld.add_action(nav2)
    ld.add_action(keepout_mask_server)
    ld.add_action(keepout_filter_info_server)
    ld.add_action(speed_mask_server)
    ld.add_action(speed_filter_info_server)
    ld.add_action(keepout_lifecycle_manager)
    ld.add_action(rviz_node)
    ld.add_action(order_manager)
    return ld