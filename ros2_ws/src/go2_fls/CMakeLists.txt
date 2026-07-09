cmake_minimum_required(VERSION 3.8)
project(go2_fls)

find_package(ament_cmake REQUIRED)

install(
  PROGRAMS
    scripts/fls_controller.py
    scripts/pointcloud_to_scan.py
    scripts/goal_to_path.py
    scripts/path_follower_fls.py
    scripts/social_path_follower.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
