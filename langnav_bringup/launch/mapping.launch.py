"""지도 만들기: 시뮬 + slam_toolbox + Nav2(지도 없이) → 자동 탐사(explore) → 지도 저장

  ros2 launch langnav_bringup mapping.launch.py gui:=true
  ros2 run langnav_py explore            # 다른 터미널: 미탐사 경계로 차례로 이동, 끝나면 maps/house 로 저장
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("langnav_bringup")
    nav2 = get_package_share_directory("nav2_bringup")
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, "launch", "sim.launch.py")),
                                 launch_arguments={"gui": LaunchConfiguration("gui")}.items()),
        Node(package="langnav_py", executable="scan_fill", parameters=[{"use_sim_time": True}]),
        Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox", output="screen",
             parameters=[os.path.join(share, "config", "slam_toolbox.yaml"), {"use_sim_time": True}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav2, "launch", "navigation_launch.py")),
                                 launch_arguments={"use_sim_time": "true",
                                                   "params_file": os.path.join(share, "config", "nav2_burger.yaml"),
                                                   }.items()),
    ])
