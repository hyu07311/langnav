"""지도 작성용 스캔 변환: /scan 의 inf(최대 거리 안에 아무것도 없음)를 range_max + 0.5 로 바꿔 /scan_slam 으로

slam_toolbox 는 inf 빔으로는 빈 공간을 칠하지 않아, 라이다 최대 거리(3.5 m)보다 넓은 공간에서는
로봇 바로 옆도 미탐사로 남는다. 최대 거리보다 먼 유한값을 주면 slam_toolbox(karto)가 최대 거리까지만
빈 공간으로 칠하고 끝점은 장애물로 찍지 않는다. 지도 작성(mapping.launch.py) 때만 쓴다.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanFill(Node):
    def __init__(self):
        super().__init__("scan_fill")
        self.pub = self.create_publisher(LaserScan, "/scan_slam", qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)

    def on_scan(self, m):
        far = m.range_max + 0.5
        m.ranges = [far if math.isinf(r) else r for r in m.ranges]
        m.range_max = far + 0.1
        self.pub.publish(m)


def main():
    rclpy.init()
    node = ScanFill()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
