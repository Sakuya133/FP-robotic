#!/usr/bin/env python3
"""Launch Gazebo Harmonic with restaurant.sdf and spawn waiter-bot (resto_waffle) in front of the kitchen."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Tetap gunakan URDF waffle untuk robot_state_publisher (wheel & TF sama persis dengan resto_waffle)
    tb3_model = os.environ.setdefault('TURTLEBOT3_MODEL', 'waffle')

    resto_bot_dir = get_package_share_directory('resto_bot')
    tb3_gazebo_dir = get_package_share_directory('turtlebot3_gazebo')
    tb3_launch_dir = os.path.join(tb3_gazebo_dir, 'launch')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')

    use_sim_time = LaunchConfiguration('use_sim_time')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    yaw_pose = LaunchConfiguration('yaw_pose')
    headless = LaunchConfiguration('headless')

    world = LaunchConfiguration('world')
    robot_sdf = os.path.join(resto_bot_dir, 'models', 'resto_waffle', 'model.sdf')
    bridge_params = os.path.join(resto_bot_dir, 'config', 'resto_waffle_bridge.yaml')

    declare_world = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(resto_bot_dir, 'worlds', 'restaurant.sdf'),
        description='Path file world .sdf yang dimuat Gazebo',
    )
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true',
    )
    # Posisi default: tepat di depan pintu dapur bawah, menghadap ke kiri (area dining, yaw = pi)
    declare_x_pose = DeclareLaunchArgument(
        'x_pose',
        default_value='1.80',
        description='Initial X position of robot (in front of kitchen)',
    )
    declare_y_pose = DeclareLaunchArgument(
        'y_pose',
        default_value='-2.40',
        description='Initial Y position of robot (in front of kitchen)',
    )
    declare_yaw_pose = DeclareLaunchArgument(
        'yaw_pose',
        default_value='3.14159',
        description='Initial yaw orientation (radians, pi = facing dining area)',
    )
    declare_headless = DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='Run Gazebo server only without GUI if true',
    )

    set_tb3_model = SetEnvironmentVariable('TURTLEBOT3_MODEL', tb3_model)

    set_gz_resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.join(tb3_gazebo_dir, 'models') + ':' + os.path.join(resto_bot_dir, 'models'),
    )

    gz_gui_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')
        ),
        condition=UnlessCondition(headless),
        launch_arguments={
            'gz_args': ['-r -v2 ', world],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    gz_headless_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')
        ),
        condition=IfCondition(headless),
        launch_arguments={
            'gz_args': ['-r -s -v2 ', world],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_launch_dir, 'robot_state_publisher.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    spawn_robot_cmd = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'resto_waffle',
            '-file', robot_sdf,
            '-x', x_pose,
            '-y', y_pose,
            '-z', '0.01',
            '-Y', yaw_pose,
        ],
        output='screen',
    )

    bridge_cmd = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '--ros-args',
            '-p',
            f'config_file:={bridge_params}',
        ],
        output='screen',
    )

    ld = LaunchDescription()
    ld.add_action(declare_world)
    ld.add_action(declare_use_sim_time)
    ld.add_action(declare_x_pose)
    ld.add_action(declare_y_pose)
    ld.add_action(declare_yaw_pose)
    ld.add_action(declare_headless)
    ld.add_action(set_tb3_model)
    ld.add_action(set_gz_resource_path)
    ld.add_action(gz_gui_cmd)
    ld.add_action(gz_headless_cmd)
    ld.add_action(robot_state_publisher_cmd)
    ld.add_action(spawn_robot_cmd)
    ld.add_action(bridge_cmd)

    return ld
