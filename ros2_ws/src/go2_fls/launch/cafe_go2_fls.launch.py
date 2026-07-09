"""FLS controller: cafe scene + leg-locked Go2 + fls_controller node.

Brings up the cafe + Go2 (same scene as cafe_go2_brain) and runs the
Type-1 FLS controller as the /cmd_vel producer instead of teleop.

Usage:
  ros2 launch go2_fls cafe_go2_fls.launch.py
  ros2 launch go2_fls cafe_go2_fls.launch.py goal_x:=0.0 goal_y:=4.0

All tuning knobs live in go2_fls/config/fls_controller.yaml.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    goal_x = LaunchConfiguration('goal_x')
    goal_y = LaunchConfiguration('goal_y')

    cafe_go2 = os.path.join(
        get_package_share_directory('go2_hunav'), 'launch', 'cafe_go2.launch.py'
    )
    params_file = os.path.join(
        get_package_share_directory('go2_fls'), 'config', 'fls_controller.yaml'
    )

    return LaunchDescription([
        DeclareLaunchArgument('goal_x', default_value='-3.0'),
        DeclareLaunchArgument('goal_y', default_value='5.0'),

        # Cafe scene: pedestrians + leg-locked Go2 (planar_move base).
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(cafe_go2),
        ),

        # FLS controller: /people + /odom -> /cmd_vel @ 20 Hz.
        Node(
            package='go2_fls',
            executable='fls_controller.py',
            name='fls_controller',
            output='screen',
            parameters=[
                params_file,
                {'goal_x': goal_x, 'goal_y': goal_y, 'use_sim_time': True},
            ],
        ),
    ])
