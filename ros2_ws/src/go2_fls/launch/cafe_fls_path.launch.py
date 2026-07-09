"""cafe + Nav2 A* path + FLS path follower (experiment 1: constant linear speed).

Extends cafe_nav_path.launch.py by adding the path_follower_fls node.
Click '2D Nav Goal' in RViz → A* computes /plan → FLS follows it.

Args:
  gui          (default false) — open gzclient
  rviz         (default true)  — open RViz
  linear_speed (default 0.25)  — constant forward speed (m/s)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_go2_fls = get_package_share_directory('go2_fls')

    gui          = LaunchConfiguration('gui')
    rviz         = LaunchConfiguration('rviz')
    linear_speed = LaunchConfiguration('linear_speed')

    declare_args = [
        DeclareLaunchArgument('gui',          default_value='false'),
        DeclareLaunchArgument('rviz',         default_value='true'),
        DeclareLaunchArgument('linear_speed', default_value='0.25'),
    ]

    # Bring up the cafe world + Nav2 planner (A*) + goal_to_path bridge.
    path_gen = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_go2_fls, 'launch', 'cafe_nav_path.launch.py')
        ),
        launch_arguments={'gui': gui, 'rviz': rviz}.items(),
    )

    # FLS node: subscribes /plan + /odom, publishes /cmd_vel.
    fls_follower = Node(
        package='go2_fls',
        executable='path_follower_fls.py',
        name='path_follower_fls',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'linear_speed': linear_speed,
        }],
    )

    return LaunchDescription(declare_args + [path_gen, fls_follower])
