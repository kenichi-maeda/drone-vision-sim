"""Sim relay: the camera page's duck lock and Fly to request, into ROS on the virtual drone.

The virtual robot's rosbridge passes reads (camera, state) but drops the page's publishes, so
this node runs inside the robot's ros2-mavros container, polls the page's /flight endpoint, and
publishes the lock on /drone_vision/yolo_detection and "fly" on /drone_vision/flight_request.

    python3 sim_page_relay.py [page_url]   # default http://192.168.215.1:8091 (the VM, seen from the robot)
"""
import json
import sys
import urllib.request

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String

PAGE = (sys.argv[1] if len(sys.argv) > 1 else "http://192.168.215.1:8091").rstrip("/")


class Relay(Node):
    def __init__(self):
        super().__init__("sim_page_relay")
        self.lock_pub = self.create_publisher(Float32MultiArray, "/drone_vision/yolo_detection", 10)
        self.fly_pub = self.create_publisher(String, "/drone_vision/flight_request", 10)
        self.failing = False
        self.create_timer(0.1, self.poll)

    def poll(self):
        try:
            state = json.loads(urllib.request.urlopen(f"{PAGE}/flight", timeout=0.5).read())
        except Exception as exc:
            if not self.failing:
                self.get_logger().warn(f"page not reachable: {exc}")
            self.failing = True
            return
        if self.failing:
            self.get_logger().info("page reachable")
        self.failing = False
        if state.get("lock"):
            self.lock_pub.publish(Float32MultiArray(data=[float(v) for v in state["lock"]]))
        if state.get("fly"):
            self.fly_pub.publish(String(data="fly"))


def main():
    rclpy.init()
    rclpy.spin(Relay())


if __name__ == "__main__":
    main()
