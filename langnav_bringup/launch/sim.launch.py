"""Gazebo house + TurtleBot3 burger (노이즈 조절 가능)

  ros2 launch langnav_bringup sim.launch.py gui:=true
  ros2 launch langnav_bringup sim.launch.py lidar_stddev:=0.03 lin_scale_bias:=0.05 obstacle:=true

오도메트리: Gazebo diff-drive 는 참값을 /odom_raw 로 내고, langnav_cpp/odom_noise 가 오차를 넣어 /odom 과 TF 를 낸다
(오차 파라미터가 0 이면 참값 그대로). LiDAR 잡음은 모델 SDF 의 <noise> stddev 를 실행 때 치환한다.
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = {
    "gui": ("false", "Gazebo 화면 (평가 때는 false)"),
    "x_pose": ("-2.0", "스폰 x"), "y_pose": ("-0.5", "스폰 y"),
    "lidar_stddev": ("0.0", "LiDAR 거리 가우시안 잡음 σ [m] (LDS-01 기준 ≈ 0.015~0.03)"),
    "lin_scale_bias": ("0.0", "전진 배율 편향 (0.05 = 5% 더 간 것으로 측정)"),
    "ang_scale_bias": ("0.0", "회전 배율 편향"),
    "lin_noise": ("0.0", "전진 비례 잡음 σ (이동량 대비)"),
    "ang_noise": ("0.0", "회전 비례 잡음 σ"),
    "slip_yaw": ("0.0", "전진 1 m 당 방향 미끄러짐 σ [rad]"),
    "noise_seed": ("0", "잡음 시드"),
    "obstacle": ("false", "움직이는 장애물"),
    "rtf": ("1.0", "목표 실시간 배율 (평가 가속용, CPU 가 따라오는 만큼만)"),
}


def robot(context):
    share = get_package_share_directory("langnav_bringup")
    stddev = LaunchConfiguration("lidar_stddev").perform(context)
    with open(os.path.join(share, "models", "burger_noisy.sdf.in"), encoding="utf8") as f:
        sdf = f.read().replace("@LIDAR_STDDEV@", stddev)
    out = os.path.join(tempfile.gettempdir(), f"langnav_burger_{os.getpid()}.sdf")
    with open(out, "w", encoding="utf8") as f:
        f.write(sdf)
    return [Node(package="gazebo_ros", executable="spawn_entity.py", output="screen",
                 arguments=["-entity", "burger", "-file", out, "-x", LaunchConfiguration("x_pose"),
                            "-y", LaunchConfiguration("y_pose"), "-z", "0.01"])]


def world(context):
    """rtf 만큼 물리 갱신 주기를 올린 월드 사본으로 gzserver 실행 (스텝 크기 0.001 s 는 그대로)."""
    share = get_package_share_directory("langnav_bringup")
    gz = get_package_share_directory("gazebo_ros")
    rtf = float(LaunchConfiguration("rtf").perform(context))
    with open(os.path.join(share, "worlds", "house.world"), encoding="utf8") as f:
        w = f.read()
    w = w.replace("<real_time_update_rate>1000.0</real_time_update_rate>",
                  f"<real_time_update_rate>{1000.0 * rtf}</real_time_update_rate>")
    w = w.replace("<real_time_factor>1</real_time_factor>", f"<real_time_factor>{rtf}</real_time_factor>")
    out = os.path.join(tempfile.gettempdir(), f"langnav_house_{os.getpid()}.world")
    with open(out, "w", encoding="utf8") as f:
        f.write(w)
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(gz, "launch", "gzserver.launch.py")),
                                     launch_arguments={"world": out}.items())]


def generate_launch_description():
    os.environ.setdefault("TURTLEBOT3_MODEL", "burger")
    share = get_package_share_directory("langnav_bringup")
    gz = get_package_share_directory("gazebo_ros")
    tb3 = get_package_share_directory("turtlebot3_gazebo")
    cfg = {k: LaunchConfiguration(k) for k in ARGS}

    ld = LaunchDescription([DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGS.items()])
    ld.add_action(OpaqueFunction(function=world))
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz, "launch", "gzclient.launch.py")),
        condition=IfCondition(cfg["gui"])))
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(tb3, "launch", "robot_state_publisher.launch.py")),
        launch_arguments={"use_sim_time": "true"}.items()))
    ld.add_action(OpaqueFunction(function=robot))
    ld.add_action(Node(package="langnav_cpp", executable="odom_noise", output="screen", parameters=[{
        "use_sim_time": True, "lin_scale_bias": cfg["lin_scale_bias"], "ang_scale_bias": cfg["ang_scale_bias"],
        "lin_noise": cfg["lin_noise"], "ang_noise": cfg["ang_noise"], "slip_yaw": cfg["slip_yaw"],
        "seed": cfg["noise_seed"]}]))

    # 움직이는 장애물: 기둥 하나를 복도에서 왕복 (좌표는 places.yaml 과 같은 map 기준 — 지도 만든 뒤 조정)
    ld.add_action(Node(package="gazebo_ros", executable="spawn_entity.py", condition=IfCondition(cfg["obstacle"]),
                       arguments=["-entity", "walker", "-file", os.path.join(share, "models", "walker.sdf"),
                                  "-x", "0.0", "-y", "0.0", "-z", "0.5"]))
    ld.add_action(Node(package="langnav_cpp", executable="moving_obstacle", condition=IfCondition(cfg["obstacle"]),
                       parameters=[os.path.join(share, "config", "obstacle.yaml"), {"use_sim_time": True}]))
    return ld
