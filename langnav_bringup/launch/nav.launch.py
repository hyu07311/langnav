"""전체 데모: 시뮬 + Nav2(AMCL, 저장된 지도) + LLM 해석 노드 + C++ 검증 노드

  (set -a; . ~/.baze.env; ros2 launch langnav_bringup nav.launch.py gui:=true rviz:=true)
  ros2 run langnav_py cli              # 다른 터미널: "실습실로 가줘", "멈춰"

sim.launch.py 의 노이즈 인자(lidar_stddev, lin_scale_bias, obstacle ...)를 그대로 넘길 수 있다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import importlib.util

# sim.launch.py 의 인자 표(ARGS)를 그대로 가져와 여기서도 선언 → 명령줄에서 넘기면 시뮬까지 전달
_spec = importlib.util.spec_from_file_location(
    "langnav_sim_launch", os.path.join(get_package_share_directory("langnav_bringup"), "launch", "sim.launch.py"))
_sim = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_sim)
SIM_ARGS = _sim.ARGS


def generate_launch_description():
    share = get_package_share_directory("langnav_bringup")
    nav2 = get_package_share_directory("nav2_bringup")
    places = os.path.join(share, "config", "places.yaml")
    ld = LaunchDescription([DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in SIM_ARGS.items()] + [
        DeclareLaunchArgument("map", default_value=os.path.join(share, "maps", "house.yaml")),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("llm", default_value="true", description="false 면 해석 노드 없이 (주행 평가용)"),
        DeclareLaunchArgument("model", default_value="claude-opus-5-5"),
    ])
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "sim.launch.py")),
        launch_arguments={k: LaunchConfiguration(k) for k in SIM_ARGS}.items()))
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, "launch", "bringup_launch.py")),
        launch_arguments={"use_sim_time": "true", "map": LaunchConfiguration("map"),
                          "params_file": os.path.join(share, "config", "nav2_burger.yaml")}.items()))
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, "launch", "rviz_launch.py")),
        condition=IfCondition(LaunchConfiguration("rviz"))))
    ld.add_action(Node(package="langnav_cpp", executable="command_validator", output="screen",
                       parameters=[{"places_file": places, "use_sim_time": True}]))
    ld.add_action(Node(package="langnav_py", executable="llm_parser", output="screen",
                       condition=IfCondition(LaunchConfiguration("llm")),
                       parameters=[{"places_file": places, "model": LaunchConfiguration("model")}]))
    return ld
