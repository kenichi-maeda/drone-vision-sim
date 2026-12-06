"""Test harness for velocity hold: measure camera flow, or fly a short test flight.

Usage: python3 -m drone_vision.velocity_hold.flight <sim|birdie> <monitor|fly>
       python3 -m drone_vision.velocity_hold.flight sim mission

- monitor: measures only and never commands the drone. Prints velocity and distance moved.
  Set RECORD_DIR to also save frames and a CSV.
- fly on sim: AUTO.TAKEOFF, hover, push forward, velocity hold, AUTO.LAND.
- mission on sim: AUTO.TAKEOFF, then the birdie mission with the sim's altitude PID and
  velocity hold: hover, turn once to find the target from the camera page, face it,
  creep in, stop at the page's "close" box size, and AUTO.LAND in front of it.
- fly on birdie: waits for the pilot to arm, holds height and velocity, turns once to
  find the duck, creeps toward it, then descends. It never arms or disarms;
  Space in Mission Control disarms. Do not run it beside birdie_flight.py.

To use velocity hold in another flight script, use control.VelocityHold and flow.FlowEstimator.
"""

import json
import os
import sys
import threading
from math import asin, atan2, copysign, cos, hypot, sin
from pathlib import Path
from time import monotonic

import cv2
import numpy as np
import rclpy
from mavros_msgs.msg import AttitudeTarget, Mavlink, State, SysStatus
from mavros_msgs.srv import CommandBool, SetMode
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Imu, Range
from std_msgs.msg import Float32MultiArray

from drone_vision.velocity_hold.control import BirdieAltitude, DuckMission, PID, VelocityHold, VoltageScale
from drone_vision.velocity_hold.flow import (
    CALIB_HEIGHT,
    CALIB_WIDTH,
    CameraModel,
    FlowConfig,
    FlowEstimator,
)
from drone_vision.velocity_hold.sim_clock import SimSpeed, px4_time

ROBOT = os.environ.get("VEHICLE_NAME", "birdie")
RECORD_DIR = os.environ.get("RECORD_DIR")
CONFIG = Path(__file__).resolve().parents[2] / "config"

RATE_HZ = 20.0           # control loop rate
HOLD_HEIGHT_M = 0.5
FLOW_FPS = 15.0          # frames per (sim) second used for flow, about the real camera rate
FLOW_TIMEOUT_S = 0.3     # older flow (in sim seconds) counts as missing
CAMERA_ARM_AGE_S = 1.0   # birdie: no takeoff without a camera frame this recent
CAMERA_LOST_S = 2.0      # birdie: come down after this long without a frame in flight
MAX_HOLD_SPEED = 0.6     # m/s; staying faster than this for 1 s during hold levels out
# Height readings. 2026-12-03, second duck hop: the reading went 0.15 to 0.36 m
# and back inside 0.2 s, several times. The drone cannot move that fast. Each
# step read as a 1 m/s climb, the brake cut the thrust, and the drone hit the
# floor twice. A step larger than JUMP_M plus JUMP_MPS times the sample gap is
# held back. If it is still there after JUMP_HOLD_S it becomes the new height,
# and it is not read as a climb.
JUMP_M = 0.05
JUMP_MPS = 1.0
JUMP_GAP_S = 0.08        # longest sample gap counted toward the allowed step
JUMP_HOLD_S = 0.5
# birdie runs the flow on its own thread. On the control thread one full-size
# frame took about 150 ms on the Pi, so the 20 Hz loop ran at about 5 Hz in
# both 2026-12-03 duck hops. BIRDIE_FLOW_THREAD=0 puts it back on the control thread.
FLOW_THREAD = os.environ.get("BIRDIE_FLOW_THREAD", "1") != "0"
HOLD = "hold"            # script step that uses velocity hold instead of a fixed tilt
DUCK_TOPIC = "/drone_vision/yolo_detection"
# birdie: what the controller saw and sent, 10 lines a second in flight and one
# a second on the ground. The separate recorder then does not need the IMU or
# the height topic, which cost it a third of a core.
TRACE_FILE = os.environ.get("BIRDIE_TRACE", "/tmp/birdie-metrics/hold.jsonl")
USE_ATTITUDE_ONLY = (AttitudeTarget.IGNORE_ROLL_RATE | AttitudeTarget.IGNORE_PITCH_RATE
                     | AttitudeTarget.IGNORE_YAW_RATE)

# Script steps are (roll, pitch, seconds) in rad.
# Positive pitch = nose down = forward; positive roll = right side down.
PLATFORMS = {
    "sim": {
        "range_topic": f"/{ROBOT}/bottom_tof_driver_node/range",
        "tilt_deg": 50.0,              # camera mount tilt, measured in sim frames
        "flow_reduce": 1,
        "z_pid": "z_pid.yaml",
        "thrust": (0.0, 0.85),
        "max_tilt": 0.10,
        "timeout_s": 150.0,
        "script": [(0.0, 0.0, 5.0), (0.0, 0.05, 2.0), (HOLD, HOLD, 15.0)],
        # sim mission: the sim runs at about 0.25-0.45x real time, so a whole
        # search, approach and landing needs more wall-clock time than the test above.
        "mission_timeout_s": 420.0,
    },
    "birdie": {
        "range_topic": f"/{ROBOT}/altitude_node/altitude",
        "tilt_deg": 60.0,              # DD24-B spec
        # Flow on the half-size picture: about 35 ms a frame on the Pi instead of 150.
        "flow_reduce": 2,
        "z_pid": "z_pid_birdie.yaml",
        # The law stays inside 42 to 53 percent. The pack-voltage scale can lift a
        # sagging pack above that, and never past 56 percent.
        "thrust": (0.34, 0.56),
        "max_tilt": 0.05,
        "timeout_s": 120.0,
        # Altitude governor runs the whole mission. The duck search only changes
        # heading and the forward speed target. The step outlasts the timeout.
        "script": [(HOLD, HOLD, 120.0)],
    },
}


def quaternion(roll, pitch, yaw):
    """(x, y, z, w) from roll, pitch, yaw."""
    cr, sr = cos(roll / 2), sin(roll / 2)
    cp, sp = cos(pitch / 2), sin(pitch / 2)
    cy, sy = cos(yaw / 2), sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


class VelocityHoldNode(Node):
    """Flight phases:
    sim:    takeoff -> offboard -> script -> land -> done
    birdie: wait -> offboard -> script -> descend -> done
    """

    def __init__(self, platform, fly, mission=False):
        super().__init__("velocity_hold")
        self.cfg = PLATFORMS[platform]
        self.sim = platform == "sim"
        self.fly = fly
        # birdie always flies the mission; the sim flies it with "sim mission".
        self.mission_mode = fly and (mission or not self.sim)
        if self.sim and self.mission_mode:
            self.script = [(HOLD, HOLD, self.cfg["mission_timeout_s"] + 60.0)]
            self.timeout_s = self.cfg["mission_timeout_s"]
        else:
            self.script = self.cfg["script"]
            self.timeout_s = self.cfg["timeout_s"]

        # Latest sensor readings
        self.state = State()
        self.range_m, self.range_time = None, 0.0
        self.h_f = None
        self.filter_time = 0.0
        self.jump_since = None        # when the reading first stepped away from the height
        self.jumps = 0                # steps held back so far, for the trace
        self.roll = self.pitch = self.yaw = 0.0
        self.accel_z = 0.0

        # Flow
        self.flow = None              # created on the first frame, sized to it
        self.sim_speed = SimSpeed()   # stays 1.0 on the real drone
        self.result, self.result_time = None, 0.0
        self.flow_job = None          # newest frame waiting for the flow thread
        self.flow_lock = threading.Lock()
        self.flow_wake = threading.Event()
        self.flow_forget = False      # drop the previous frame: the height was re-seeded
        self.flow_thread = None
        self.flow_failed = False
        self.last_frame = 0.0
        self.image_time = 0.0
        self.refused = False  # this arm was refused; it stays refused until disarmed

        # Monitor totals since the start, in the starting heading
        self.frames = self.valid_frames = 0
        self.moved_x = self.moved_y = self.turned = 0.0
        self.last_stamp = None
        self.last_log = 0.0

        if RECORD_DIR:
            Path(RECORD_DIR).mkdir(parents=True, exist_ok=True)
            self.record = Path(RECORD_DIR) / "log.csv"
            self.record.write_text("frame,stamp,height,roll,pitch,valid,vx,vy,yaw_rate,inliers\n")

        sensor = qos_profile_sensor_data
        self.create_subscription(State, "/mavros/state", self.on_state, 10)
        self.create_subscription(Range, self.cfg["range_topic"], self.on_range, sensor)
        self.create_subscription(Imu, "/mavros/imu/data", self.on_imu, sensor)
        self.create_subscription(CompressedImage, f"/{ROBOT}/camera_node/image/compressed", self.on_image, sensor)
        if self.sim:
            self.create_subscription(Mavlink, "/uas1/mavlink_source", self.on_mavlink, sensor)

        if fly:
            self.setup_flight()
        else:
            self.phase = "monitor"
            self.create_timer(1.0, self.print_monitor)
        self.log(f"{platform} {'fly' if fly else 'monitor'}: robot {ROBOT}, height from {self.cfg['range_topic']}")

    def setup_flight(self):
        """Controllers, flight state, and the MAVROS publisher and services."""
        low, high = self.cfg["thrust"]
        self.altitude = PID.from_yaml(CONFIG / self.cfg["z_pid"], out_min=low, out_max=high)
        self.alt_law = None if self.sim else BirdieAltitude.from_yaml(CONFIG / self.cfg["z_pid"])
        self.pack = VoltageScale()
        if not self.sim:
            self.create_subscription(SysStatus, "/mavros/sys_status", self.on_pack, 10)
        self.hold = VelocityHold.from_yaml(CONFIG / "velocity_pid.yaml", max_tilt=self.cfg["max_tilt"])
        if not self.mission_mode:
            self.mission = None
        elif self.sim:
            self.mission = DuckMission(hold_m=HOLD_HEIGHT_M)
        else:
            self.mission = DuckMission()
        self.mission_phase = "hover"
        self.duck, self.duck_time = None, 0.0
        if self.mission is not None:
            self.create_subscription(Float32MultiArray, DUCK_TOPIC, self.on_duck, 10)

        self.phase = "takeoff" if self.sim else "wait"
        self.start = monotonic()      # for the timeout; birdie restarts it when the pilot arms
        self.phase_start = 0.0
        self.step = 0                 # index into the script
        self.hold_yaw = 0.0           # heading held for the whole flight
        self.thrust = 0.0             # last thrust sent, for the log
        self.sent_roll = self.sent_pitch = 0.0
        self.trace, self.trace_time, self.trace_flush = None, 0.0, 0.0
        if not self.sim or self.mission_mode:
            trace_file = TRACE_FILE if not self.sim else os.environ.get("SIM_TRACE", "/tmp/sim-metrics/hold.jsonl")
            try:
                Path(trace_file).parent.mkdir(parents=True, exist_ok=True)
                self.trace = open(trace_file, "a", buffering=1 << 16)
            except OSError as error:
                self.get_logger().warn(f"no flight trace: {error}")
        self.hold_off = False         # set by the speed guard
        self.fast_s = 0.0             # how long the speed guard has seen high speed
        self.alt_started = False      # first height sample must not kick the derivative
        self.lock_logged = False
        self.last_tick = None
        self.tick_dt = 0.0
        self.last_request = 0.0

        best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.setpoint_pub = self.create_publisher(AttitudeTarget, "/mavros/setpoint_raw/attitude", best_effort)
        self.set_mode = self.create_client(SetMode, "/mavros/set_mode")
        self.arming = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.params = self.create_client(SetParameters, "/mavros/setpoint_raw/set_parameters")
        self.thrust_scaling_ok = self.params_pending = False
        self.create_timer(1.0, self.set_thrust_scaling)
        self.create_timer(1.0 / RATE_HZ, self.tick)

    def log(self, text):
        self.get_logger().info(text)

    # --- sensors -----------------------------------------------------------------

    def on_state(self, msg):
        self.state = msg

    def on_range(self, msg):
        reading = float(msg.range)
        # birdie reads about 0.02 m on the floor, and the altitude node publishes 0 below 0.04 m.
        if reading < max(0.05, float(msg.min_range)) or reading > float(msg.max_range):
            return
        now = monotonic()
        gap = now - self.range_time
        self.range_m, self.range_time = reading, now
        tilted = reading * cos(self.roll) * cos(self.pitch)
        if self.h_f is None or gap > 1.0:
            self.seed_height(tilted, now)
            return
        if abs(tilted - self.h_f) > JUMP_M + JUMP_MPS * min(gap, JUMP_GAP_S):
            # Too far for one sample. Keep the last height while it lasts.
            if self.jump_since is None:
                self.jump_since = now
                self.jumps += 1
            if now - self.jump_since >= JUMP_HOLD_S:
                self.seed_height(tilted, now)
            return
        self.jump_since = None
        dt = max(0.02, now - self.filter_time)
        self.filter_time = now
        delta = tilted - self.h_f
        # Follow a real climb. Do not snap the rest of the way after 0.2 s:
        # that step became a derivative spike and the thrust slammed to 34 percent.
        max_step = 2.0 * dt
        self.h_f += delta if abs(delta) <= max_step else copysign(max_step, delta)

    def seed_height(self, height, now):
        """Start the height again at this reading, without a climb from the old one."""
        self.h_f = height
        self.filter_time = now
        self.jump_since = None
        self.flow_forget = True
        law = getattr(self, "alt_law", None)
        if law is not None:
            law.rebase()

    def on_pack(self, msg):
        first = self.pack.volts is None
        self.pack.add(msg.voltage_battery / 1000.0, monotonic())
        if first and self.pack.volts is not None:
            self.log(f"pack {self.pack.volts:.2f} V, thrust scale {self.pack.scale:.2f}")

    def on_duck(self, msg):
        """Latest duck lock from the camera page."""
        self.duck, self.duck_time = [float(v) for v in msg.data], monotonic()

    def on_imu(self, msg):
        """Roll, pitch, yaw from the IMU quaternion."""
        q = msg.orientation
        self.roll = atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        self.pitch = asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        self.yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.accel_z = float(msg.linear_acceleration.z)

    def on_mavlink(self, msg):
        """Sim only: PX4's clock, to measure how fast the sim runs."""
        t = px4_time(msg.msgid, msg.payload64)
        if t is not None:
            self.sim_speed.add(t, monotonic())

    def height(self, max_age=1.0):
        """Filtered height above the floor in m, or None without a recent reading."""
        if self.h_f is None or monotonic() - self.range_time > max_age:
            return None
        return self.h_f

    def on_image(self, msg):
        """Hand a camera frame to the flow.

        The floor mask is built once, on the first frame, and that frame is not
        tracked. Building it on the first airborne frame blocked the thrust
        commands for more than a second and PX4 dropped the motors.
        """
        self.image_time = monotonic()
        if self.flow is None:
            gray = cv2.imdecode(np.frombuffer(msg.data, np.uint8), self.decode_flag())
            if gray is not None:
                self.start_flow(*gray.shape[::-1])
            return
        height = self.height()
        if height is None or (self.fly and self.phase != "script"):
            return  # flow only while flying, to keep CPU free
        now = monotonic()
        if now - self.last_frame < 1.0 / (FLOW_FPS * self.sim_speed.factor):
            return  # skip frames so flow sees about the real camera rate in sim time
        self.last_frame = now

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        job = (msg.data, stamp, height, self.roll, self.pitch, now)
        if self.flow_thread is None:
            self.run_flow(job)
            return
        with self.flow_lock:
            self.flow_job = job  # a frame the thread has not started is replaced
        self.flow_wake.set()

    def decode_flag(self):
        return cv2.IMREAD_REDUCED_GRAYSCALE_2 if self.cfg["flow_reduce"] == 2 else cv2.IMREAD_GRAYSCALE

    def flow_loop(self):
        """Flow thread: always the newest frame. The control loop never waits for it."""
        while True:
            self.flow_wake.wait()
            self.flow_wake.clear()
            with self.flow_lock:
                job, self.flow_job = self.flow_job, None
            if job is None:
                continue
            try:
                self.run_flow(job)
            except Exception as error:  # noqa: BLE001 - one bad frame must not end the flow
                if not self.flow_failed:
                    self.flow_failed = True
                    self.get_logger().warn(f"flow frame failed: {error!r}")

    def run_flow(self, job):
        """Decode one frame and measure the velocity since the previous one."""
        data, stamp, height, roll, pitch, now = job
        gray = cv2.imdecode(np.frombuffer(data, np.uint8), self.decode_flag())
        if gray is None:
            return
        if self.flow_forget:
            self.flow_forget = False
            self.flow.forget()
        result = self.flow.update(gray, stamp, height, roll, pitch)
        self.result, self.result_time = result, now
        self.frames += 1

        if not self.fly:
            self.add_to_monitor(result, stamp)
        if RECORD_DIR:
            (Path(RECORD_DIR) / f"{self.frames:05d}.jpg").write_bytes(bytes(data))
            with self.record.open("a") as f:
                f.write(f"{self.frames},{stamp:.4f},{height:.4f},{roll:.4f},{pitch:.4f},"
                        f"{int(result.valid)},{result.vx:.4f},{result.vy:.4f},"
                        f"{result.yaw_rate:.4f},{result.num_inliers}\n")

    def start_flow(self, width, height):
        reduce = self.cfg["flow_reduce"]
        config = FlowConfig.for_reduced(reduce)
        self.flow = FlowEstimator(CameraModel.front(self.cfg["tilt_deg"], width, height), config)
        self.log(f"camera {width}x{height} for flow, tilt {self.cfg['tilt_deg']} deg")
        if abs(width / height - CALIB_WIDTH / CALIB_HEIGHT) > 0.01:
            self.get_logger().warn(f"calibration is for {CALIB_WIDTH}x{CALIB_HEIGHT}; flow scale may be wrong")
        if self.fly and not self.sim and FLOW_THREAD:
            cv2.setNumThreads(1)  # the Pi's four cores are busy; four OpenCV threads were no faster
            self.flow_thread = threading.Thread(target=self.flow_loop, name="flow", daemon=True)
            self.flow_thread.start()
            self.log("flow runs on its own thread")

    def velocity(self):
        """(vx, vy, valid): latest flow in m/s of simulated time (plain m/s on the real drone)."""
        r, speed = self.result, self.sim_speed.factor
        fresh = r is not None and (monotonic() - self.result_time) * speed < FLOW_TIMEOUT_S
        if not (fresh and r.valid):
            return 0.0, 0.0, False
        return r.vx / speed, r.vy / speed, True

    # --- monitor -------------------------------------------------------------------

    def add_to_monitor(self, result, stamp):
        """Integrate flow into distance moved and degrees turned."""
        dt = 0.0 if self.last_stamp is None else stamp - self.last_stamp
        self.last_stamp = stamp
        if not result.valid:
            return
        self.valid_frames += 1
        self.turned += result.yaw_rate * dt
        c, s = cos(self.turned), sin(self.turned)
        self.moved_x += (result.vx * c - result.vy * s) * dt
        self.moved_y += (result.vx * s + result.vy * c) * dt

    def print_monitor(self):
        if self.result is None:
            self.log(f"waiting for camera and height (height {self.height()})")
            return
        r, speed = self.result, self.sim_speed.factor  # latest reading, however old
        sim = f" | sim speed {speed:.2f}" if self.sim else ""
        self.log(f"v fwd {r.vx / speed:+.2f} left {r.vy / speed:+.2f} m/s | "
                 f"moved fwd {self.moved_x:+.2f} left {self.moved_y:+.2f} m, "
                 f"turned {np.rad2deg(self.turned):+.0f} deg | "
                 f"height {self.height() or 0:.2f} m | "
                 f"{self.frames} frames, {100 * self.valid_frames // max(1, self.frames)}% valid, "
                 f"{r.num_inliers} inliers{sim}")

    # --- flight --------------------------------------------------------------------

    def tick(self):
        """One step of the flight, RATE_HZ times a second."""
        now = monotonic()
        dt = 0.0 if self.last_tick is None else now - self.last_tick
        self.last_tick = now
        self.tick_dt = dt
        height = self.height()
        end = "land" if self.sim else "descend"
        self.write_trace(now, height)

        # Stop when disarmed; come down on timeout or (sim) lost height.
        # On birdie, stay up and go back to STABILIZED so the pilot can arm again.
        # A latched termination (status 8) is not cleared by a mode change.
        if self.phase not in ("wait", "takeoff") and not self.state.armed:
            if self.sim:
                self.go("done", "disarmed")
            else:
                self.reset_flight()
                self.go("wait", "disarmed")
            return
        if self.phase in ("takeoff", "offboard", "script") and now - self.start > self.timeout_s:
            self.go(end, "flight timeout")
        elif self.sim and self.phase in ("offboard", "script") and height is None:
            self.go("land", "height reading lost")

        if self.phase == "wait":  # birdie: the pilot arms from Mission Control
            locked = self.state.system_status == 8 or "655360" in self.state.mode
            if locked:
                if not self.lock_logged:
                    self.log("Flight controller is locked. Not changing mode.")
                    self.lock_logged = True
            else:
                self.lock_logged = False
                if self.state.mode not in ("", "STABILIZED"):
                    self.request("STABILIZED")
            if not self.state.armed:
                self.refused = False
            if self.state.armed and not locked:
                # Blind, the drone cannot hold position or find the duck. The motors
                # stay at the idle of the zero stick until the pilot disarms.
                if self.refused or now - self.image_time > CAMERA_ARM_AGE_S:
                    self.refused = True
                    if now - self.last_log > 1.0:
                        self.last_log = now
                        self.log("No camera picture. Not taking off. Disarm.")
                else:
                    self.start = now
                    self.go_offboard("armed by the pilot")
        elif self.phase == "takeoff":  # sim: PX4 takes off by itself
            self.request("AUTO.TAKEOFF", arm=True)
            if height is not None and height > 0.4:
                self.go_offboard(f"airborne at {height:.2f} m")
        elif self.phase == "offboard":  # stream level setpoints until PX4 accepts OFFBOARD
            self.send_setpoint(0.0, 0.0, height, dt)
            if self.sim or now - self.start > 1.2:  # birdie: wait out PX4's 1 s motor spool-up first
                self.request("OFFBOARD")
            if now - self.last_log > 1.0:
                self.last_log = now
                height_text = "no height" if height is None else f"height {height:.2f} m"
                self.log(f"Waiting for OFFBOARD. Mode {self.state.mode or 'none'}. "
                         f"Thrust {self.thrust:.0%}. {height_text}.")
            if self.state.mode == "OFFBOARD":
                self.altitude.reset()
                self.alt_started = False
                if self.alt_law is not None:
                    self.alt_law.reset()
                self.go("script", "OFFBOARD confirmed")
        elif self.phase == "script":
            if not self.sim and now - self.image_time > CAMERA_LOST_S:
                self.go("descend", "camera picture stopped")
                self.send_setpoint(0.0, 0.0, None, dt, thrust=self.cfg["thrust"][0])
                return
            self.fly_script(now, height, dt)
        elif self.phase == "land":  # sim: PX4 lands by itself
            self.request("AUTO.LAND")
        elif self.phase == "descend":  # birdie: low thrust until the pilot disarms
            self.send_setpoint(0.0, 0.0, None, dt, thrust=self.cfg["thrust"][0])

    def write_trace(self, now, height):
        """Append one JSON line. A failure here stops the trace and never the flight."""
        if self.trace is None or now - self.trace_time < (1.0 if self.phase == "wait" else 0.1):
            return
        self.trace_time = now
        try:
            vx, vy, valid = self.velocity()
            mission = self.mission
            row = {
                "t": round(self.get_clock().now().nanoseconds * 1e-9, 3),
                "phase": self.phase,
                "mission": None if mission is None else mission.phase,
                "armed": bool(self.state.armed),
                "mode": self.state.mode,
                "height": None if height is None else round(height, 3),
                "raw": None if self.range_m is None else round(self.range_m, 3),
                "roll": round(self.roll, 4),
                "pitch": round(self.pitch, 4),
                "yaw": round(self.yaw, 4),
                "hold_yaw": round(self.hold_yaw, 4),
                "thrust": round(self.thrust, 4),
                "sent_roll": round(self.sent_roll, 4),
                "sent_pitch": round(self.sent_pitch, 4),
                "vx": round(vx, 3),
                "vy": round(vy, 3),
                "flow": bool(valid),
                "camera_age": round(min(now - self.image_time, 999.0), 2),
                "flow_age": round(min(now - self.result_time, 999.0), 2),
                "tick": round(self.tick_dt, 3),
                "accel_z": round(self.accel_z, 2),
                "jumps": self.jumps,
                "pack": None if self.pack.volts is None else round(self.pack.volts, 2),
                "scale": round(self.pack.scale, 3),
                "k": None if self.alt_law is None else round(self.alt_law.k, 4),
                "climb": None if self.alt_law is None else round(self.alt_law.climb, 3),
                "duck": None if mission is None else mission.code,
                "duck_error": None if mission is None else round(mission.error, 3),
                "duck_cy": None if mission is None else round(mission.center_y, 3),
                "duck_h": None if mission is None else round(mission.box_h, 3),
                "turned": None if mission is None else round(mission.turned, 3),
            }
            self.trace.write(json.dumps(row, separators=(",", ":")) + "\n")
            if now - self.trace_flush >= 1.0:
                self.trace_flush = now
                self.trace.flush()
        except Exception as error:  # noqa: BLE001 - the trace must never stop a flight
            self.trace = None
            self.get_logger().warn(f"flight trace stopped: {error}")

    def go_offboard(self, reason):
        self.hold_yaw = self.yaw
        self.go("offboard", f"{reason}, holding heading {self.hold_yaw:.2f} rad")

    def fly_script(self, now, height, dt):
        """Fly the current script step; move to the next one when its time is up."""
        roll, pitch, duration = self.script[self.step]
        forward, yaw_rate = 0.0, 0.0
        if self.mission is not None:
            # The mission's turn rate, settle and stop times are in seconds of
            # flight. In the sim those are sim seconds (factor 1.0 on birdie).
            speed = self.sim_speed.factor
            phase, yaw_cmd, yaw_rate, forward = self.mission.step(
                dt * speed, height, self.yaw, self.duck, (now - self.duck_time) * speed)
            if phase != self.mission_phase:
                self.log(f"mission {self.mission_phase} -> {phase}")
                self.mission_phase = phase
                self.hold_off = False
                self.fast_s = 0.0
            if phase == "land":
                if self.sim:
                    # PX4 lands in place, in front of the target where the drone stopped.
                    self.go("land", f"mission: {self.mission.reason}")
                    return
                self.go("descend", f"mission: {self.mission.reason}")
                self.send_setpoint(0.0, 0.0, None, dt, thrust=self.cfg["thrust"][0])
                return
            if yaw_cmd is not None:
                self.hold_yaw = yaw_cmd
        if roll == HOLD:
            roll, pitch = self.velocity_hold(dt, forward, yaw_rate != 0.0)
        self.send_setpoint(roll, pitch, height, dt)

        if now - self.last_log > 0.5:
            self.last_log = now
            vx, vy, valid = self.velocity()
            sim = f", sim speed {self.sim_speed.factor:.2f}" if self.sim else ""
            raw = 0.0 if self.range_m is None else self.range_m
            feed = ""
            if self.alt_law is not None:
                feed = f", feedforward {self.alt_law.k:.2f}, pack {self.pack.volts or 0:.1f} V x{self.pack.scale:.2f}"
            label = f"step {self.step}"
            if self.mission is not None:
                mission = self.mission
                label = (f"mission {mission.phase}: turned {mission.turned:.2f} rad, "
                         f"heading {self.hold_yaw:+.2f}, duck code {mission.code} "
                         f"error {mission.error:+.2f}")
            self.log(f"{label}: v=({vx:+.2f}, {vy:+.2f}) m/s valid={valid}, "
                     f"roll {roll:+.3f} pitch {pitch:+.3f}, height {height or 0:.2f} m, "
                     f"raw {raw:.2f} m, thrust {self.thrust:.2f}{feed}{sim}")

        if now - self.phase_start > duration:
            self.step += 1
            self.phase_start = now
            self.hold.reset()
            if self.step == len(self.script):
                self.go("land" if self.sim else "descend", "script finished")

    def velocity_hold(self, dt, forward=0.0, yawing=False):
        """Roll/pitch that hold the forward speed target (0 means stop), from camera flow."""
        vx, vy, valid = self.velocity()

        # Speed guard: still fast after 1 s of braking levels out. Not counted while yawing,
        # because the turn can look like translation and must not cancel the search.
        fast = valid and not yawing and hypot(vx, vy) > MAX_HOLD_SPEED
        self.fast_s = self.fast_s + dt * self.sim_speed.factor if fast else 0.0
        if self.fast_s > 1.0 and not self.hold_off:
            self.hold_off = True
            self.get_logger().warn(f"over {MAX_HOLD_SPEED} m/s for 1 s during hold: leveling out, hold off")

        return self.hold.step(vx - forward, vy, dt * self.sim_speed.factor, valid and not self.hold_off)

    def reset_flight(self):
        """Forget one hop so the next arm starts from the hover thrust again."""
        self.altitude.reset()
        if self.alt_law is not None:
            self.alt_law.reset()
        self.hold.reset()
        if self.mission is not None:
            self.mission.reset()
            self.mission_phase = "hover"
        self.step = 0
        self.hold_off = False
        self.fast_s = 0.0
        self.alt_started = False
        self.last_tick = None

    def send_setpoint(self, roll, pitch, height, dt, thrust=None):
        """Attitude at the held heading; thrust from the altitude PID (hover guess K without height)."""
        if thrust is None:
            if self.alt_law is not None:
                # Birdie: 42 to 53 percent at every height, scaled for the pack voltage.
                # 34 percent is the descent.
                thrust = self.alt_law.step(height, dt) * self.pack.scale
            elif height is None:
                thrust = self.altitude._k
            else:
                err = HOLD_HEIGHT_M - height
                # The first real height is not a sudden jump from zero error.
                if not self.alt_started:
                    self.altitude.err = err
                    self.alt_started = True
                    dt = 0.0
                thrust = self.altitude.step(err, dt)
        low, high = self.cfg["thrust"]
        self.thrust = min(high, max(low, thrust))
        self.sent_roll, self.sent_pitch = float(roll), float(pitch)

        msg = AttitudeTarget()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.type_mask = USE_ATTITUDE_ONLY
        o = msg.orientation
        o.x, o.y, o.z, o.w = quaternion(roll, pitch, self.hold_yaw)
        msg.thrust = float(self.thrust)
        self.setpoint_pub.publish(msg)

    def set_thrust_scaling(self):
        """MAVROS drops attitude setpoints while thrust_scaling is NaN (its default), so set it to 1."""
        if self.thrust_scaling_ok or self.params_pending or not self.params.service_is_ready():
            return
        value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=1.0)
        request = SetParameters.Request(parameters=[Parameter(name="thrust_scaling", value=value)])
        self.params_pending = True
        self.params.call_async(request).add_done_callback(self.on_thrust_scaling)

    def on_thrust_scaling(self, future):
        self.params_pending = False
        result = future.result()
        self.thrust_scaling_ok = bool(result and result.results and result.results[0].successful)
        self.log("thrust_scaling set to 1" if self.thrust_scaling_ok else "thrust_scaling not set yet, retrying")

    def request(self, mode, arm=False):
        """Ask for a mode (and arming, sim only) at most once a second until PX4 confirms."""
        now = monotonic()
        if now - self.last_request < 1.0:
            return
        self.last_request = now
        if self.state.mode != mode and self.set_mode.service_is_ready():
            self.set_mode.call_async(SetMode.Request(custom_mode=mode))
        if arm and not self.state.armed and self.arming.service_is_ready():
            self.arming.call_async(CommandBool.Request(value=True))

    def go(self, phase, reason):
        self.log(f"{self.phase} -> {phase}: {reason}")
        self.phase, self.phase_start = phase, monotonic()
        self.trace_time = 0.0  # the next tick writes a trace line for the new phase
        self.trace_flush = 0.0  # and puts it on disk


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("-")]  # ignore ROS arguments
    if len(args) != 2 or args[0] not in PLATFORMS or args[1] not in ("monitor", "fly", "mission"):
        sys.exit(__doc__)
    if args[1] == "mission" and args[0] != "sim":
        sys.exit("mission is for the sim. On birdie, fly already runs the mission.")
    cv2.setNumThreads(1)  # leave the other cores to PX4, the camera and the simulator
    rclpy.init()
    node = VelocityHoldNode(args[0], args[1] in ("fly", "mission"), mission=args[1] == "mission")
    try:
        while rclpy.ok() and node.phase != "done":
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
