"""터미널에서 로봇에게 말하기: 한 줄 입력 → /langnav/command, 진행 상황(/langnav/feedback) 출력

  ros2 run langnav_py cli
"""
import json
import sys
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

ICON = {"parsed": "🧠", "accepted": "🚗", "arrived": "✅", "rejected": "⛔", "failed": "❌",
        "stopped": "🛑", "stop_keyword": "🛑", "error": "⚠️"}


class Cli(Node):
    def __init__(self):
        super().__init__("langnav_cli")
        self.pub = self.create_publisher(String, "/langnav/command", 10)
        self.create_subscription(String, "/langnav/feedback", self.on_feedback, 10)

    def on_feedback(self, msg):
        e = json.loads(msg.data)
        t = e.get("type")
        if t == "parsed":
            line = f"해석 {e['output']} ({e['latency']} s)"
        elif t == "stop_keyword":
            line = f"정지 키워드 감지: \"{e['text']}\" (언어모델 거치지 않음)"
        else:
            line = " ".join(x for x in (e.get("place", ""), e.get("text", "")) if x)
        print(f"\r  {ICON.get(t, '·')} {line}\n> ", end="", flush=True)


def main():
    rclpy.init()
    node = Cli()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    print("로봇에게 할 말을 입력하세요 (예: 실습실로 가줘 / 멈춰). 종료: Ctrl+D")
    try:
        for line in iter(lambda: input("> "), None):
            if line.strip():
                node.pub.publish(String(data=line.strip()))
    except (EOFError, KeyboardInterrupt):
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0)
