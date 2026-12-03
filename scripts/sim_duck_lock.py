"""Sim stand-in for yolo-dashboard/server.py's duck lock (test tool, not for the repo).

Takes the sim detector's 8-field box on /drone_vision/yolo_detection and republishes it
with server.py's range code as a 9th field on /drone_vision/duck_lock:
4 box touches the picture edge, 2 under 48 px tall, 3 over 260 px tall, else 1.
"""
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

FRAME_W, FRAME_H = 480, 640   # sim camera frame
DUCK_MIN_H, DUCK_MAX_H = 7, 40   # server.py uses 48, 260 for the real duck; scaled to the small sim duckie
EDGE = 2.0                    # px


class DuckLock(Node):
    def __init__(self):
        super().__init__("duck_lock_sim")
        self.pub = self.create_publisher(Float32MultiArray, "/drone_vision/duck_lock", 10)
        self.create_subscription(Float32MultiArray, "/drone_vision/yolo_detection", self.on_det, 10)
        self.last_log = 0.0

    def on_det(self, msg):
        d = list(msg.data)
        if len(d) < 8:
            return
        cx, cy, w, h = d[2] * FRAME_W, d[3] * FRAME_H, d[6] * FRAME_W, d[7] * FRAME_H
        edge = cx - w / 2 <= EDGE or cy - h / 2 <= EDGE or cx + w / 2 >= FRAME_W - EDGE or cy + h / 2 >= FRAME_H - EDGE
        code = 4.0 if edge else 2.0 if h < DUCK_MIN_H else 3.0 if h > DUCK_MAX_H else 1.0
        out = Float32MultiArray()
        out.data = [float(v) for v in d[:8]] + [code]
        self.pub.publish(out)
        now = time.time()
        if now - self.last_log > 1.0:
            self.last_log = now
            self.get_logger().info(f"duck box {h:.0f} px tall, error x {d[4]:+.2f} -> code {code:.0f}")


rclpy.init()
rclpy.spin(DuckLock())
