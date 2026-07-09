"""Nav2 global path generation — cafe map, no humans, no local planner.

Loads the saved cafe map, brings up the A* planner (NavFn), and lets you
click a goal in RViz to see the planned path drawn as a line.

Workflow:
  1. ros2 launch go2_fls cafe_nav_path.launch.py
  2. Wait for RViz to open and the map to appear.
  3. In RViz toolbar: click "2D Nav Goal" (the arrow icon), then click anywhere
     on the map that is reachable from the robot spawn (0, 0).
  4. A green path line appears on /plan — that is the A* result.

Args:
  gui   (default false) — also open gzclient
  rviz  (default true)  — open RViz
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    Shutdown,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    # ---- Paths ------------------------------------------------------------
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    pkg_go2_desc   = get_package_share_directory('go2_description')
    pkg_go2_fls    = get_package_share_directory('go2_fls')
    pkg_hunav_wrap = get_package_share_directory('hunav_gazebo_wrapper')

    cafe_world       = os.path.join(pkg_hunav_wrap, 'worlds', 'cafe.world')
    go2_xacro        = os.path.join(pkg_go2_desc, 'urdf', 'go2.xacro')
    nav2_params_file = os.path.join(pkg_go2_fls, 'config', 'nav2_planner.yaml')
    map_file         = os.path.join(pkg_go2_fls, 'config', 'cafe_map.yaml')
    go2_share_parent = os.path.dirname(pkg_go2_desc)

    # ---- Args -------------------------------------------------------------
    gui  = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')

    declare_args = [
        DeclareLaunchArgument('gui',  default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
    ]

    # ---- Gazebo env -------------------------------------------------------
    set_model_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=os.environ.get('GAZEBO_MODEL_PATH', '') + os.pathsep + go2_share_parent,
    )

    # ---- Gazebo server ----------------------------------------------------
    gzserver = ExecuteProcess(
        cmd=[
            'gzserver', cafe_world,
            '-s', 'libgazebo_ros_init.so',
            '-s', 'libgazebo_ros_factory.so',
        ],
        output='screen',
        shell=False,
        on_exit=Shutdown(),
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')
        ),
        condition=IfCondition(gui),
    )

    # ---- Robot state publisher + spawn -----------------------------------
    robot_description = ParameterValue(
        Command(['xacro ', go2_xacro, ' lidar:=false']),  # no lidar needed here
        value_type=str,
    )
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )
    spawn_go2 = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'robot',
            '-x', '0.0', '-y', '0.0', '-z', '0.33',
        ],
    )

    # ---- Static TF: map -> odom (identity) --------------------------------
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        output='screen',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
    )

    # ---- Nav2: map server -------------------------------------------------
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'use_sim_time': True, 'yaml_filename': map_file}],
    )

    # ---- Nav2: A* global planner -----------------------------------------
    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[nav2_params_file, {'use_sim_time': True}],
    )

    # ---- Nav2: lifecycle manager (activates map_server + planner_server) --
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

    # ---- Goal → path bridge (RViz click → A* → /plan) -------------------
    goal_to_path = Node(
        package='go2_fls',
        executable='goal_to_path.py',
        name='goal_to_path',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # ---- RViz -------------------------------------------------------------
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        condition=IfCondition(rviz),
        arguments=['-d', os.path.join(
            get_package_share_directory('go2_hunav'), 'rviz', 'cafe.rviz')],
    )

    # Delay everything 3 s to let gzserver finish loading the world.
    delayed = TimerAction(period=3.0, actions=[
        rsp, spawn_go2, static_tf,
        map_server, planner_server, lifecycle_manager,
        goal_to_path, rviz_node,
    ])

    return LaunchDescription(
        declare_args + [set_model_path, gzserver, gzclient, delayed]
    )
