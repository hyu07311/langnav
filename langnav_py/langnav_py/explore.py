"""자동 탐사로 지도 만들기 (mapping.launch.py 와 같이 실행)

  ros2 run langnav_py explore --ros-args -p map_path:=$HOME/langnav_ws/src/langnav/langnav_bringup/maps/house

/map 에서 미탐사 경계(free 칸 옆에 unknown 이 있는 칸)를 묶어 가장 가까운 큰 경계로 Nav2 이동을 반복하고,
경계가 없어지거나 시간이 다 되면 map_saver 로 지도를 저장한다.
"""
import math
import os
import subprocess
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from scipy import ndimage
from tf2_ros import Buffer, TransformException, TransformListener

MIN_CLUSTER = 8          # 이보다 작은 경계 묶음은 무시 (칸)
GOAL_TIMEOUT = 90.0      # s
TOTAL_TIMEOUT = 20 * 60  # s
BLACKLIST_R = 0.6        # 실패한 목표 근처는 다시 안 감 (m)


class Explorer(Node):
    def __init__(self):
        super().__init__("explore")
        self.map_path = self.declare_parameter(
            "map_path", os.path.expanduser("~/langnav_ws/src/langnav/langnav_bringup/maps/house")).value
        self.grid = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", lambda m: setattr(self, "grid", m), qos)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.blacklist = []

    def spin_around(self, sec=14.0):
        """제자리 한 바퀴 — 주변을 지도에 채운다 (처음, 그리고 경계가 안 보일 때)."""
        cmd = Twist()
        cmd.angular.z = 0.5
        end = time.monotonic() + sec
        while time.monotonic() < end:
            self.cmd.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.1)
        self.cmd.publish(Twist())
        self.wait(2.0)

    def wait(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def robot_xy(self):
        try:
            t = self.tf.lookup_transform("map", "base_footprint", Time())
            return t.transform.translation.x, t.transform.translation.y
        except TransformException:
            return None

    def frontiers(self):
        g = self.grid
        a = np.array(g.data, dtype=np.int16).reshape(g.info.height, g.info.width)
        free, unknown = a == 0, a == -1
        near_unknown = ndimage.binary_dilation(unknown, structure=np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]]))
        # 벽(점유) 바로 옆 경계는 목표로 부적합 → 점유 칸에서 2칸 이상 떨어진 free 만
        far_from_wall = ~ndimage.binary_dilation(a > 50, iterations=3)
        front = free & near_unknown & far_from_wall
        labels, n = ndimage.label(front, structure=np.ones((3, 3)))
        res, ox, oy = g.info.resolution, g.info.origin.position.x, g.info.origin.position.y
        out = []
        for i in range(1, n + 1):
            ys, xs = np.nonzero(labels == i)
            if len(xs) < MIN_CLUSTER:
                continue
            # 묶음 중심에 가장 가까운 실제 경계 칸을 목표로
            cx, cy = xs.mean(), ys.mean()
            k = int(np.argmin((xs - cx) ** 2 + (ys - cy) ** 2))
            out.append((ox + (xs[k] + 0.5) * res, oy + (ys[k] + 0.5) * res, len(xs)))
        return out

    def go(self, x, y):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.w = 1.0
        fut = self.nav.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            return False
        res = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res, timeout_sec=GOAL_TIMEOUT)
        if not res.done():
            gh.cancel_goal_async()
            return False
        return res.result().status == 4   # SUCCEEDED

    def run(self):
        self.get_logger().info("Nav2 · /map 기다리는 중")
        self.nav.wait_for_server()
        while self.grid is None or self.robot_xy() is None:
            rclpy.spin_once(self, timeout_sec=0.5)
        self.spin_around()
        t0 = time.monotonic()
        empty = 0
        while time.monotonic() - t0 < TOTAL_TIMEOUT:
            self.wait(1.5)   # 지도 갱신(1 s 주기) 기다림
            rx, ry = self.robot_xy() or (0.0, 0.0)
            cands = [f for f in self.frontiers()
                     if all(math.hypot(f[0] - bx, f[1] - by) > BLACKLIST_R for bx, by in self.blacklist)]
            if not cands:
                empty += 1
                if empty >= 3:
                    self.get_logger().info("남은 경계 없음 — 탐사 끝")
                    break
                self.spin_around()
                continue
            empty = 0
            # 가까우면서 큰 경계 우선
            x, y, n = min(cands, key=lambda f: math.hypot(f[0] - rx, f[1] - ry) - 0.02 * f[2])
            self.get_logger().info(f"경계 {len(cands)}개 → ({x:.2f}, {y:.2f}) 크기 {n}")
            if not self.go(x, y):
                self.get_logger().warn("  도착 실패 — 이 근처는 제외")
            self.blacklist.append((x, y))   # 도착했든 아니든 같은 곳은 다시 고르지 않음
        os.makedirs(os.path.dirname(self.map_path), exist_ok=True)
        self.get_logger().info(f"지도 저장: {self.map_path}.yaml")
        subprocess.run(["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", self.map_path,
                        "--ros-args", "-p", "use_sim_time:=true"], check=False)


def main():
    rclpy.init()
    node = Explorer()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
