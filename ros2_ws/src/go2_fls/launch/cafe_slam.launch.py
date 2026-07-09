"""SLAM mapping launch — cafe world, no humans, Go2 + VLP-16 lidar.

Brings up the raw cafe.world (no HuNavSim injection), spawns the leg-locked
Go2 with its Velodyne VLP-16, converts the pointcloud to a 2D laser scan,
and runs slam_toolbox in async mapping mode.

Workflow:
  1. ros2 launch go2_fls cafe_slam.launch.py
  2. In another shell: ros2 run teleop_twist_keyboard teleop_twist_keyboard
     Drive around until the whole cafe appears in RViz.
  3. Save the map:
       ros2 run nav2_map_server map_saver_cli \\
           -f /home/dev/ros2_ws/src/go2_fls/config/cafe_map
     This writes cafe_map.pgm + cafe_map.yaml into go2_fls/config/.

Args:
  gui   (default false) — also open gzclient (heavy; may crash on iGPU)
  rviz  (default true)  — open RViz showing the map being built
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
    pkg_gazebo_ros   = get_package_share_directory('gazebo_ros')
    pkg_go2_desc     = get_package_share_directory('go2_description')
    pkg_go2_fls      = get_package_share_directory('go2_fls')
    pkg_hunav_wrap   = get_package_share_directory('hunav_gazebo_wrapper')

    # Raw cafe.world — no HuNavPlugin injected, no agents.
    cafe_world       = os.path.join(pkg_hunav_wrap, 'worlds', 'cafe.world')
    go2_xacro        = os.path.join(pkg_go2_desc, 'urdf', 'go2.xacro')
    slam_params_file = os.path.join(pkg_go2_fls, 'config', 'slam_toolbox.yaml')

    # go2_description share parent so package://go2_description/... meshes resolve.
    go2_share_parent = os.path.dirname(pkg_go2_desc)

    # ---- Args -------------------------------------------------------------
    gui  = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')

    declare_args = [
        DeclareLaunchArgument('gui',  default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
    ]

    # ---- Gazebo model / resource paths ------------------------------------
    # GAZEBO_MODEL_PATH already contains /opt/gazebo_models (set in image ENV).
    # Append the go2 mesh parent so the robot model resolves in gzserver.
    set_model_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=os.environ.get('GAZEBO_MODEL_PATH', '') + os.pathsep + go2_share_parent,
    )

    # ---- Gazebo server (raw cafe.world, no agents) ------------------------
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

    # ---- Robot state publisher (URDF with lidar) --------------------------
    robot_description = ParameterValue(
        Command(['xacro ', go2_xacro, ' lidar:=true']),
        value_type=str,
    )
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    # ---- Spawn Go2 into Gazebo (planar_move base, leg-locked) ------------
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

    # ---- Static TF: map -> odom (identity, same as all other launches) ---
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        output='screen',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
    )

    # ---- PointCloud2 -> LaserScan converter (for slam_toolbox) -----------
    pc2scan = Node(
        package='go2_fls',
        executable='pointcloud_to_scan.py',
        name='pointcloud_to_scan',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # ---- slam_toolbox async mapper ----------------------------------------
    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params_file, {'use_sim_time': True}],
    )

    # ---- RViz — shows /map (being built) + /scan + robot TF -------------
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        condition=IfCondition(rviz),
        arguments=['-d', os.path.join(
            get_package_share_directory('go2_hunav'), 'rviz', 'cafe.rviz')],
    )

    # Spawn and SLAM start slightly after gzserver is up.
    delayed = TimerAction(period=3.0, actions=[
        rsp, spawn_go2, static_tf, pc2scan, slam, rviz_node,
    ])

    return LaunchDescription(
        declare_args + [set_model_path, gzserver, gzclient, delayed]
    )
