#!/usr/bin/env python3
"""Mapping restoran dalam satu perintah: Gazebo + slam_toolbox + RViz.

Pakai:
  ros2 launch resto_bot mapping.launch.py
Setir robot dari terminal lain (teleop butuh keyboard, jadi tidak ikut di sini):
  TURTLEBOT3_MODEL=waffle ros2 run turtlebot3_teleop teleop_keyboard
Simpan peta selagi launch ini masih jalan:
  ros2 run nav2_map_server map_saver_cli -f restaurant --ros-args -p use_sim_time:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    resto_bot_dir = get_package_share_directory('resto_bot')
    slam_toolbox_dir = get_package_share_directory('slam_toolbox')

    headless = LaunchConfiguration('headless')
    rviz = LaunchConfiguration('rviz')
    slam_params_file = LaunchConfiguration('slam_params_file')

    # Gazebo + robot. Posisi spawn menjadi titik (0,0) peta, jadi jangan diubah
    # tanpa mengecek ulang config/tables.yaml.
    world_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(resto_bot_dir, 'launch', 'restaurant_world.launch.py')
        ),
        launch_arguments={'headless': headless, 'use_sim_time': 'true'}.items(),
    )

    slam_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_dir, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'slam_params_file': slam_params_file,
        }.items(),
    )

    rviz_cmd = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(resto_bot_dir, 'rviz', 'mapping.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='Run Gazebo server only without GUI if true'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Open RViz if true'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(
                resto_bot_dir, 'config', 'mapper_params_restaurant.yaml'),
            description='slam_toolbox parameter file'),
        world_cmd,
        slam_cmd,
        rviz_cmd,
    ])
