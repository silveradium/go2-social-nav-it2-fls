"""Cafe + 4 humans + Nav2 A* + blended social FLS (path following + avoidance).

Click '2D Nav Goal' in RViz → A* path appears → robot follows it while
blending away from any human that gets within influence_range.

Args:
  gui              (default false) — open gzclient
  rviz             (default true)
  linear_speed     (default 0.4)   — base forward speed m/s
  influence_range  (default 5.0)   — human influence radius m
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_go2_fls    = get_package_share_directory('go2_fls')
    pkg_go2_hunav  = get_package_share_directory('go2_hunav')
    pkg_hunav_wrap = get_package_share_directory('hunav_gazebo_wrapper')

    map_file         = os.path.join(pkg_go2_fls, 'config', 'cafe_map.yaml')
    nav2_params_file = os.path.join(pkg_go2_fls, 'config', 'nav2_planner.yaml')
    cafe_isolated    = os.path.join(pkg_go2_hunav, 'launch', 'cafe_isolated.launch.py')

    gui             = LaunchConfiguration('gui')
    rviz            = LaunchConfiguration('rviz')
    linear_speed    = LaunchConfiguration('linear_speed')
    influence_range = LaunchConfiguration('influence_range')

    declare_args = [
        DeclareLaunchArgument('gui',             default_value='false'),
        DeclareLaunchArgument('rviz',            default_value='true'),
        DeclareLaunchArgument('linear_speed',    default_value='0.4'),
        DeclareLaunchArgument('influence_range', default_value='5.0'),
    ]

    # ---- Cafe + 4 humans + Go2 (planar_move, no lidar) -------------------
    cafe_humans = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(cafe_isolated),
        launch_arguments={
            'use_go2':            'true',
            'base':               'planar_move',
            'lidar':              'false',
            'rviz':               rviz,
            'gui':                gui,
            'configuration_file': 'agents_cafe_4humans.yaml',
        }.items(),
    )

    # ---- Nav2: map server + A* planner + lifecycle -----------------------
    # Delayed to let gzserver + hunav pipeline finish starting (~6 s).
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'use_sim_time': True, 'yaml_filename': map_file}],
    )
    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[nav2_params_file, {'use_sim_time': True}],
    )
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_planning',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['map_server', 'planner_server'],
        }],
    )

    # ---- goal_to_path: RViz click → ComputePathToPose → /plan ------------
    goal_to_path = Node(
        package='go2_fls',
        executable='goal_to_path.py',
        name='goal_to_path',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # ---- Social FLS: /plan + /odom + /people → /cmd_vel -----------------
    social_fls = Node(
        package='go2_fls',
        executable='social_path_follower.py',
        name='social_path_follower',
        output='screen',
        parameters=[{
            'use_sim_time':          True,
            'linear_speed':          linear_speed,
            'human_influence_range': influence_range,
        }],
    )

    nav2_and_fls = TimerAction(period=8.0, actions=[
        map_server, planner_server, lifecycle_manager, goal_to_path, social_fls,
    ])

    return LaunchDescription(declare_args + [cafe_humans, nav2_and_fls])
