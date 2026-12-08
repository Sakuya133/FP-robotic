#!/usr/bin/env python3
"""bringup.launch.py - SATU perintah untuk menyalakan robot pelayan di world bawaan.

    ros2 launch resto_bot bringup.launch.py

Urutan yang dinyalakan:
  1. Gazebo (server + GUI) memuat world turtlebot3_world + spawn TurtleBot3 burger.
  2. Nav2 lengkap (map_server + AMCL + planner + controller) pakai nav2_params.yaml kita.
  3. RViz (opsional) untuk melihat map, robot, laser, dan jalur.
  4. order_manager (use_nav2:=true) -> langsung siap menerima pesanan di /order.

Semua path default memakai get_package_share_directory('resto_bot'), BUKAN path absolut,
supaya jalan di laptop siapa pun setelah `colcon build`.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # -----------------------------------------------------------------
    # TURTLEBOT3_MODEL=burger di-set DUA kali:
    #  (a) langsung di os.environ di sini -> supaya launch file bawaan
    #      turtlebot3 yang membaca os.environ['TURTLEBOT3_MODEL'] SAAT IMPORT
    #      (spawn_turtlebot3.launch.py) tidak KeyError.
    #  (b) lewat SetEnvironmentVariable -> supaya semua proses anak
    #      (Gazebo, Nav2, dll) ikut mewarisi. User tak perlu export manual.
    # -----------------------------------------------------------------
    os.environ.setdefault('TURTLEBOT3_MODEL', 'burger')

    resto_bot_dir = get_package_share_directory('resto_bot')
    tb3_gazebo_dir = get_package_share_directory('turtlebot3_gazebo')
    tb3_launch_dir = os.path.join(tb3_gazebo_dir, 'launch')
    nav2_launch_dir = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')
    rviz_config = os.path.join(
        get_package_share_directory('nav2_bringup'), 'rviz', 'nav2_default_view.rviz')

    # --- Launch configurations (dibaca saat runtime) ---
    world = LaunchConfiguration('world')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    tables_file = LaunchConfiguration('tables_file')
    mode = LaunchConfiguration('mode')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz = LaunchConfiguration('rviz')

    # =================================================================
    # ARGUMEN (semua punya default; bisa di-override dari CLI)
    # =================================================================
    declare_world = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(tb3_gazebo_dir, 'worlds', 'turtlebot3_world.world'),
        description='File world Gazebo. Default = turtlebot3_world (nanti ganti world restoran).')
    declare_map = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(resto_bot_dir, 'maps', 'tb3_world.yaml'),
        description='Peta untuk map_server + AMCL.')
    declare_params = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(resto_bot_dir, 'config', 'nav2_params.yaml'),
        description='Parameter Nav2 (adaptasi burger).')
    declare_tables = DeclareLaunchArgument(
        'tables_file',
        default_value=os.path.join(resto_bot_dir, 'config', 'tables_dummy.yaml'),
        description='Koordinat dapur + meja untuk order_manager.')
    declare_mode = DeclareLaunchArgument(
        'mode', default_value='fifo',
        description='Urutan layani batch: fifo | optimal.')
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Pakai jam simulasi (Gazebo /clock).')
    declare_rviz = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Nyalakan RViz atau tidak (true/false).')

    # --- Env var (lihat catatan di atas) ---
    set_tb3_model = SetEnvironmentVariable('TURTLEBOT3_MODEL', 'burger')
    set_gz_resource = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.join(tb3_gazebo_dir, 'models'))

    # =================================================================
    # 1. GAZEBO: server (memuat world) + client (GUI)
    #    Dinyalakan manual lewat ros_gz_sim supaya argumen `world` benar-benar
    #    berpengaruh (turtlebot3_world.launch.py meng-hardcode world-nya).
    # =================================================================
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r -s -v2 ', world],
                          'on_exit_shutdown': 'true'}.items())
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-g -v2 '}.items())

    # robot_state_publisher + spawn burger: include dari turtlebot3_gazebo.
    # spawn_turtlebot3 juga menyalakan ros_gz_bridge (/scan, /cmd_vel, /odom, /tf).
    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_launch_dir, 'robot_state_publisher.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items())
    # Posisi spawn = titik awal SLAM saat peta dibuat -> map(0,0) = dapur. Jangan diubah.
    spawn_tb3 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_launch_dir, 'spawn_turtlebot3.launch.py')),
        launch_arguments={'x_pose': '-2.0', 'y_pose': '-0.5'}.items())

    # =================================================================
    # 2. NAV2: map_server + AMCL (lokalisasi) + planner + controller.
    #    Pakai nav2_bringup/bringup_launch.py (paling simpel & stabil di Jazzy;
    #    turtlebot3_navigation2 hanya membungkus ini + RViz hardcoded).
    #    autostart=true -> lifecycle langsung aktif tanpa klik manual.
    # =================================================================
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_launch_dir, 'bringup_launch.py')),
        launch_arguments={
            'map': map_yaml,
            'use_sim_time': use_sim_time,
            'params_file': params_file,
            'autostart': 'true',
        }.items())

    # =================================================================
    # 3. RVIZ (opsional). Config bawaan Nav2 sudah menampilkan map, robot,
    #    laser scan, costmap, dan jalur (path) global/lokal.
    # =================================================================
    rviz_node = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
        output='screen')

    # =================================================================
    # 4. ORDER_MANAGER (mode Nav2 nyata).
    #    use_nav2:=true -> node ini sendiri yang memanggil setInitialPose(dapur)
    #    + waitUntilNav2Active(), jadi robot langsung terlokalisasi TANPA klik
    #    "2D Pose Estimate" di RViz.
    #
    #    TimerAction 10 detik: waitUntilNav2Active() memang gerbang utamanya, TAPI
    #    setInitialPose dipanggil lebih dulu. Kalau order_manager start sebelum
    #    AMCL subscribe, pesan /initialpose bisa hilang (QoS volatile) -> robot
    #    tak terlokalisasi. Delay kecil memberi Gazebo + lifecycle Nav2 waktu
    #    bangun dulu, sehingga setInitialPose pasti diterima. Nilai aman untuk demo.
    # =================================================================
    order_manager = TimerAction(
        period=10.0,
        actions=[Node(
            package='resto_bot', executable='order_manager', name='order_manager',
            parameters=[{
                'use_nav2': True,
                'tables_file': tables_file,
                'mode': mode,
                'use_sim_time': use_sim_time,
            }],
            output='screen')])

    ld = LaunchDescription()
    # argumen dulu
    for a in (declare_world, declare_map, declare_params, declare_tables,
              declare_mode, declare_use_sim_time, declare_rviz):
        ld.add_action(a)
    # env
    ld.add_action(set_tb3_model)
    ld.add_action(set_gz_resource)
    # node/urutan nyala
    ld.add_action(gzserver)
    ld.add_action(gzclient)
    ld.add_action(robot_state_publisher)
    ld.add_action(spawn_tb3)
    ld.add_action(nav2)
    ld.add_action(rviz_node)
    ld.add_action(order_manager)
    return ld
