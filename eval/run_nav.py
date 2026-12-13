"""주행 평가 (조건 하나): 실행 중인 시뮬 + Nav2 + 검증 노드에 목적지 명령을 N번 보내고 결과를 CSV 에 덧붙인다

- 명령은 검증 노드 입력(/langnav/parsed)에 바로 넣는다 — 언어모델 편차를 빼고 주행만 본다 (해석은 run_parse.py 에서 따로).
- 목적지는 장소 사전에서 무작위(직전과 다른 곳). 다음 회차는 이전 도착 지점에서 출발.
- 성공 = 시간 안에 Nav2 도착. 최종 오차는 Gazebo 참값 위치 기준. 실패하면 로봇을 목적지로 옮기고 위치 추정을 다시 맞춘 뒤 계속.
- 출발 지연 = 명령 → 첫 /cmd_vel (0 이 아닌 속도), 벽시계 기준.

  python3 eval/run_nav.py --condition clean --runs 20      (시뮬은 nav.launch.py llm:=false 로 미리 실행)
"""
import argparse
import csv
import json
import math
import os
import random
import time

import rclpy
import yaml
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import GetEntityState, SetEntityState
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__))
FIELDS = ["condition", "run", "start", "goal", "success", "status", "duration_sim_s", "dispatch_latency_s",
          "final_err_m", "amcl_err_m", "true_x", "true_y", "goal_x", "goal_y"]


class Runner(Node):
    def __init__(self):
        super().__init__("nav_eval")
        self.parsed = self.create_publisher(String, "/langnav/parsed", 10)
        self.stop = self.create_publisher(String, "/langnav/stop", 10)
        self.initpose = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.events, self.first_cmd, self.sim_t, self.amcl = [], None, 0.0, None
        self.create_subscription(String, "/langnav/feedback", lambda m: self.events.append(json.loads(m.data)), 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(Clock, "/clock", lambda m: setattr(self, "sim_t", m.clock.sec + m.clock.nanosec * 1e-9),
                                 qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose",
                                 lambda m: setattr(self, "amcl", (m.pose.pose.position.x, m.pose.pose.position.y)),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.get_cli = self.create_client(GetEntityState, "/gazebo/get_entity_state")
        self.set_cli = self.create_client(SetEntityState, "/gazebo/set_entity_state")
        self.clear = [self.create_client(ClearEntireCostmap, f"/{c}/clear_entirely_{c}")
                      for c in ("global_costmap", "local_costmap")]

    def on_cmd(self, m):
        if self.first_cmd is None and abs(m.linear.x) + abs(m.angular.z) > 1e-3:
            self.first_cmd = time.monotonic()

    def call(self, cli, req, timeout=5.0):
        cli.wait_for_service(timeout_sec=timeout)
        f = cli.call_async(req)
        rclpy.spin_until_future_complete(self, f, timeout_sec=timeout)
        return f.result()

    def truth(self):
        r = self.call(self.get_cli, GetEntityState.Request(name="burger", reference_frame="world"))
        p = r.state.pose.position
        return p.x, p.y

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def reset_to(self, x, y, yaw_deg):
        """실패 뒤 복구: 로봇을 (x, y) 로 옮기고 AMCL · 코스트맵을 다시 맞춤."""
        self.stop.publish(String(data="eval reset"))
        self.spin_for(1.0)
        st = EntityState(name="burger", reference_frame="world")
        st.pose.position.x, st.pose.position.y, st.pose.position.z = x, y, 0.01
        st.pose.orientation.z, st.pose.orientation.w = math.sin(math.radians(yaw_deg) / 2), math.cos(
            math.radians(yaw_deg) / 2)
        self.call(self.set_cli, SetEntityState.Request(state=st))
        self.spin_for(1.0)
        ip = PoseWithCovarianceStamped()
        ip.header.frame_id = "map"
        ip.pose.pose = st.pose
        ip.pose.covariance[0] = ip.pose.covariance[7] = 0.05
        ip.pose.covariance[35] = 0.05
        self.initpose.publish(ip)
        self.spin_for(2.0)
        for c in self.clear:
            self.call(c, ClearEntireCostmap.Request())
        self.spin_for(1.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--condition", required=True)
    ap.add_argument("--runs", type=int, default=20)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--timeout", type=float, default=150.0, help="회당 제한 시간 (시뮬 시간 s)")
    ap.add_argument("--places", default=os.path.join(HERE, "..", "langnav_bringup", "config", "places.yaml"))
    ap.add_argument("--out", default=os.path.join(HERE, "results", "nav_runs.csv"))
    a = ap.parse_args()

    places = {p["name"]: p for p in yaml.safe_load(open(a.places, encoding="utf8"))["places"]}
    rng = random.Random(a.seed)
    rclpy.init()
    n = Runner()
    n.spin_for(3.0)
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    new = not os.path.exists(a.out)
    f = open(a.out, "a", encoding="utf8", newline="")
    w = csv.DictWriter(f, fieldnames=FIELDS)
    if new:
        w.writeheader()

    start = "(시작 위치)"
    ok_count = 0
    for i in range(1, a.runs + 1):
        goal = rng.choice([k for k in places if k != start])
        g = places[goal]
        n.events.clear()
        n.first_cmd = None
        t0, s0 = time.monotonic(), n.sim_t
        n.parsed.publish(String(data=json.dumps({"place": goal, "action": "go"}, ensure_ascii=False)))
        status = "timeout"
        while n.sim_t - s0 < a.timeout:
            rclpy.spin_once(n, timeout_sec=0.05)
            done = [e for e in n.events if e.get("type") in ("arrived", "failed", "rejected")]
            if done:
                status = done[0]["type"]
                break
        dur = n.sim_t - s0
        n.spin_for(0.5)
        tx, ty = n.truth()
        err = math.hypot(tx - g["x"], ty - g["y"])
        amcl_err = math.hypot(tx - n.amcl[0], ty - n.amcl[1]) if n.amcl else float("nan")
        success = status == "arrived"
        ok_count += success
        lat = (n.first_cmd - t0) if n.first_cmd else float("nan")
        w.writerow({"condition": a.condition, "run": i, "start": start, "goal": goal, "success": int(success),
                    "status": status, "duration_sim_s": round(dur, 1), "dispatch_latency_s": round(lat, 3),
                    "final_err_m": round(err, 3), "amcl_err_m": round(amcl_err, 3), "true_x": round(tx, 3),
                    "true_y": round(ty, 3), "goal_x": g["x"], "goal_y": g["y"]})
        f.flush()
        print(f"[{a.condition}] {i:2d}/{a.runs} {start} → {goal}: {status} {dur:5.1f}s 오차 {err:.2f} m "
              f"(위치추정 오차 {amcl_err:.2f}) 성공 {ok_count}/{i}", flush=True)
        if not success:
            n.reset_to(g["x"], g["y"], g["yaw"])
        start = goal
    f.close()
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
