"""/langnav/command (한국어) → 정지 키워드면 /langnav/stop, 아니면 LLM 해석 결과를 /langnav/parsed 로

검증은 하지 않는다 — LLM 출력 원문을 그대로 C++ command_validator 에 넘긴다.
"""
import json
import threading

import anthropic
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from langnav_py.parser import DEFAULT_MODEL, CommandParser, is_stop, load_catalog


class LlmParserNode(Node):
    def __init__(self):
        super().__init__("llm_parser")
        path = self.declare_parameter("places_file", "").value
        model = self.declare_parameter("model", DEFAULT_MODEL).value
        effort = self.declare_parameter("effort", "low").value
        self.catalog = load_catalog(path)
        self.parser = CommandParser(self.catalog, model, effort)
        self.parsed_pub = self.create_publisher(String, "/langnav/parsed", 10)
        self.stop_pub = self.create_publisher(String, "/langnav/stop", 10)
        self.fb_pub = self.create_publisher(String, "/langnav/feedback", 10)
        self.create_subscription(String, "/langnav/command", self.on_command, 10)
        self.lock = threading.Lock()
        self.get_logger().info(f"llm_parser ready (model {model}, effort {effort}, 장소 {len(self.catalog['places'])}곳)")

    def emit(self, type_, **kw):
        self.fb_pub.publish(String(data=json.dumps({"type": type_, **kw}, ensure_ascii=False)))

    def on_command(self, msg):
        text = msg.data.strip()
        if not text:
            return
        if is_stop(text, self.catalog):
            self.stop_pub.publish(String(data=text))
            self.emit("stop_keyword", text=text)
            return
        threading.Thread(target=self.parse, args=(text,), daemon=True).start()

    def parse(self, text):
        with self.lock:   # 한 번에 하나씩 (순서 보장)
            try:
                out, sec = self.parser.parse(text)
            except anthropic.APIStatusError as e:
                self.emit("error", text=f"언어모델 API 오류 {e.status_code}")
                return
            except anthropic.APIConnectionError:
                self.emit("error", text="언어모델 API 연결 실패")
                return
            self.emit("parsed", text=text, output=out, latency=round(sec, 2))
            self.parsed_pub.publish(String(data=out))


def main():
    rclpy.init()
    node = LlmParserNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
