"""Sim test flight: take off, hold height with the LX altitude PID, fly a tilt script, land.

    python3 -m drone_vision.velocity_hold.flight_test
"""

import os
from math import asin, atan2, cos, sin
from pathlib import Path
from time import monotonic

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, Thrust
from mavros_msgs.srv import CommandBool, SetMode
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, Range

from drone_vision.velocity_hold.pid import PID

ROBOT_NAME = os.environ.get("VEHICLE_NAME", "birdie")
Z_PID_FILE = Path(__file__).resolve().parents[2] / "config" / "z_pid.yaml"
RATE_HZ = 20.0
HOLD_HEIGHT_M = 0.5
TAKEOFF_DONE_M = 0.4
THRUST_CAP = 0.85
TILT_RAD = 0.05            # about 3 degrees
RANGE_TIMEOUT_S = 0.5
FLIGHT_TIMEOUT_S = 120.0

# (roll, pitch, seconds). Positive pitch = nose down = forward; positive roll = right side down
SCRIPT = [
    (0.0, 0.0, 5.0),
    (0.0, TILT_RAD, 2.0), (0.0, 0.0, 3.0),
    (0.0, -TILT_RAD, 2.0), (0.0, 0.0, 3.0),
    (TILT_RAD, 0.0, 2.0), (0.0, 0.0, 3.0),
    (-TILT_RAD, 0.0, 2.0), (0.0, 0.0, 4.0),
]


def quaternion(roll, pitch, yaw):
    """(x, y, z, w) from roll, pitch, yaw."""
    cr, sr = cos(roll / 2), sin(roll / 2)
    cp, sp = cos(pitch / 2), sin(pitch / 2)
    cy, sy = cos(yaw / 2), sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


class FlightTest(Node):
    def __init__(self):
        super().__init__("flight_test")
        self.altitude = PID.from_yaml(Z_PID_FILE, out_max=THRUST_CAP)
        self.state = State()
        self.range_m, self.range_time = None, 0.0
        self.roll = self.pitch = self.yaw = 0.0
        self.hold_yaw = None
        self.phase, self.phase_start, self.start = "takeoff", monotonic(), monotonic()
        self.step, self.last_request, self.last_tick = 0, 0.0, None

        self.create_subscription(State, "/mavros/state", self.on_state, 10)
        self.create_subscription(Range, f"/{ROBOT_NAME}/bottom_tof_driver_node/range",
                                 self.on_range, qos_profile_sensor_data)
        self.create_subscription(Imu, "/mavros/imu/data", self.on_imu, qos_profile_sensor_data)
        self.attitude_pub = self.create_publisher(PoseStamped, "/mavros/setpoint_attitude/attitude", 10)
        self.thrust_pub = self.create_publisher(Thrust, "/mavros/setpoint_attitude/thrust", 10)
        self.set_mode = self.create_client(SetMode, "/mavros/set_mode")
        self.arming = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.create_timer(1.0 / RATE_HZ, self.tick)
        self.get_logger().info(f"Flight test: hold {HOLD_HEIGHT_M} m, gains from {Z_PID_FILE.name}")

    def on_state(self, msg):
        self.state = msg

    def on_range(self, msg):
        if msg.min_range <= msg.range <= msg.max_range:
            self.range_m, self.range_time = msg.range, monotonic()

    def on_imu(self, msg):
        q = msg.orientation
        self.roll = atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        self.pitch = asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        self.yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def tick(self):
        now = monotonic()
        dt = 0.0 if self.last_tick is None else now - self.last_tick
        self.last_tick = now
        height = None if self.range_m is None else self.range_m * cos(self.roll) * cos(self.pitch)

        if self.phase not in ("land", "done"):
            if now - self.start > FLIGHT_TIMEOUT_S:
                self.go("land", "flight timeout")
            elif self.phase != "takeoff" and now - self.range_time > RANGE_TIMEOUT_S:
                self.go("land", "height reading lost")

        if self.phase == "takeoff":
            self.request("AUTO.TAKEOFF", arm=True)
            if height is not None and height > TAKEOFF_DONE_M:
                self.hold_yaw = self.yaw
                self.go("offboard", f"airborne at {height:.2f} m, holding heading {self.hold_yaw:.2f} rad")
        elif self.phase == "offboard":
            self.send_setpoint(0.0, 0.0, height, dt)
            self.request("OFFBOARD")
            if self.state.mode == "OFFBOARD":
                self.altitude.reset()
                self.go("script", "OFFBOARD confirmed")
        elif self.phase == "script":
            roll, pitch, duration = SCRIPT[self.step]
            self.send_setpoint(roll, pitch, height, dt)
            if now - self.phase_start > duration:
                self.step += 1
                self.phase_start = now
                if self.step == len(SCRIPT):
                    self.go("land", "script finished")
                else:
                    r, p, _ = SCRIPT[self.step]
                    self.get_logger().info(f"step {self.step}: roll {r:+.2f}, pitch {p:+.2f}, height {height or 0:.2f} m")
        elif self.phase == "land":
            self.request("AUTO.LAND")
            if not self.state.armed:
                self.go("done", "landed and disarmed")

    def send_setpoint(self, roll, pitch, height, dt):
        """Level-or-tilted attitude at the held heading, thrust from the altitude PID."""
        thrust = self.altitude.step(HOLD_HEIGHT_M - height, dt) if height is not None else self.altitude._k
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = "map"
        o = pose.pose.orientation
        o.x, o.y, o.z, o.w = quaternion(roll, pitch, self.hold_yaw)
        self.attitude_pub.publish(pose)
        self.thrust_pub.publish(Thrust(header=pose.header, thrust=float(thrust)))

    def request(self, mode, arm=False):
        """Ask for a mode (and arming) at most once a second until PX4 confirms."""
        now = monotonic()
        if now - self.last_request < 1.0:
            return
        self.last_request = now
        if self.state.mode != mode and self.set_mode.service_is_ready():
            self.set_mode.call_async(SetMode.Request(custom_mode=mode))
        if arm and not self.state.armed and self.arming.service_is_ready():
            self.arming.call_async(CommandBool.Request(value=True))

    def go(self, phase, reason):
        self.get_logger().info(f"{self.phase} -> {phase}: {reason}")
        self.phase, self.phase_start = phase, monotonic()


def main():
    rclpy.init()
    node = FlightTest()
    try:
        while rclpy.ok() and node.phase != "done":
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
