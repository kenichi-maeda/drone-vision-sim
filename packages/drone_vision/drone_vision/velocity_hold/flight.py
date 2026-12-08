"""Test harness for velocity hold: measure camera flow, or fly a short test flight.

Usage: python3 -m drone_vision.velocity_hold.flight <sim|birdie> <monitor|fly>

- monitor: measures only and never commands the drone. Prints velocity and distance moved.
  Set RECORD_DIR to also save frames and a CSV.
- fly on sim: AUTO.TAKEOFF, hover, push forward, velocity hold, AUTO.LAND.
- fly on birdie: waits for the pilot to arm, holds height and velocity, turns once to
  find the duck, creeps toward it, then descends. It never arms or disarms;
  Space in Mission Control disarms. Do not run it beside birdie_flight.py.

To use velocity hold in another flight script, use control.VelocityHold and flow.FlowEstimator.
"""

import os
import sys
from math import asin, atan2, copysign, cos, hypot, sin
from pathlib import Path
from time import monotonic

import cv2
import numpy as np
import rclpy
from mavros_msgs.msg import AttitudeTarget, Mavlink, State
from mavros_msgs.srv import CommandBool, SetMode
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Imu, Range
from std_msgs.msg import Float32MultiArray, String

from drone_vision.velocity_hold.control import BirdieAltitude, DuckMission, PID, VelocityHold
from drone_vision.velocity_hold.flow import (
    CALIB_HEIGHT,
    CALIB_WIDTH,
    CameraModel,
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
MAX_HOLD_SPEED = 0.6     # m/s; staying faster than this for 1 s during hold levels out
HOLD = "hold"            # script step that uses velocity hold instead of a fixed tilt
DUCK_TOPIC = os.environ.get("DUCK_TOPIC", "/drone_vision/yolo_detection")
USE_ATTITUDE_ONLY = (AttitudeTarget.IGNORE_ROLL_RATE | AttitudeTarget.IGNORE_PITCH_RATE
                     | AttitudeTarget.IGNORE_YAW_RATE)

# Script steps are (roll, pitch, seconds) in rad.
# Positive pitch = nose down = forward; positive roll = right side down.
PLATFORMS = {
    "sim": {
        "range_topic": f"/{ROBOT}/bottom_tof_driver_node/range",
        "tilt_deg": 50.0,              # camera mount tilt, measured in sim frames
        "z_pid": "z_pid.yaml",
        "thrust": (0.0, 0.85),
        "max_tilt": 0.10,
        "timeout_s": 150.0,
        "script": [(0.0, 0.0, 5.0), (0.0, 0.05, 2.0), (HOLD, HOLD, 15.0)],
    },
    # Sim test of the birdie duck mission: same DuckMission and velocity hold, with the
    # sim's thrust (hover near 70 percent), height sensor and clock. Someone arms it.
    "sim_nav": {
        "range_topic": f"/{ROBOT}/bottom_tof_driver_node/range",
        "tilt_deg": 50.0,
        "z_pid": "z_pid.yaml",
        "thrust": (0.55, 0.85),        # 55 percent is the slow descent in the sim
        "max_tilt": 0.05,
        "timeout_s": 180.0,            # the slower search below needs about 70 s for a circle
        "scan_rate": 0.09,             # rad/s, half birdie's: the camera page detects only 1-2 times a second here
        "center": 0.30,                # wider centring band: fewer stop-and-turn switches with the slow sim detector
        "approach_mps": 0.10,          # slower approach so the detector keeps up
        "hold_m": 0.30,                # birdie's hold height
        "takeoff_thrust": 0.74,        # above the sim hover, as birdie starts at 50 with no height
        "script": [(HOLD, HOLD, 120.0)],
    },
    "birdie": {
        "range_topic": f"/{ROBOT}/altitude_node/altitude",
        "tilt_deg": 60.0,              # DD24-B spec
        "z_pid": "z_pid_birdie.yaml",
        "thrust": (0.34, 0.50),        # 50 percent lifted; more than that has hit the cage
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

    def __init__(self, platform, fly):
        super().__init__("velocity_hold")
        self.cfg = PLATFORMS[platform]
        self.sim = platform == "sim"
        self.platform = platform
        self.sim_clock = platform in ("sim", "sim_nav")
        self.fly = fly

        # Latest sensor readings
        self.state = State()
        self.range_m, self.range_time = None, 0.0
        self.range_rejects = 0
        self.h_f = None
        self.filter_time = 0.0
        self.height_gap = 0.0
        self.roll = self.pitch = self.yaw = 0.0

        # Flow
        self.flow = None              # created on the first frame, sized to it
        self.sim_speed = SimSpeed()   # stays 1.0 on the real drone
        self.result, self.result_time = None, 0.0
        self.last_frame = 0.0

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
        if self.sim_clock:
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
        self.alt_law = BirdieAltitude.from_yaml(CONFIG / self.cfg["z_pid"]) if self.platform == "birdie" else None
        self.hold = VelocityHold.from_yaml(CONFIG / "velocity_pid.yaml", max_tilt=self.cfg["max_tilt"])
        self.mission = None if self.sim else DuckMission()
        if self.mission is not None:
            for key, attr in (("scan_rate", "SCAN_RATE"), ("center", "CENTER"), ("approach_mps", "APPROACH_MPS")):
                if key in self.cfg:
                    setattr(self.mission, attr, self.cfg[key])
        self.mission_phase = "hover"
        self.duck, self.duck_time = None, 0.0
        if self.mission is not None:
            self.create_subscription(Float32MultiArray, DUCK_TOPIC, self.on_duck, 10)
        # sim_nav: the camera page's Fly to publishes "fly"; the script then arms itself.
        self.fly_request_time = None
        if self.platform == "sim_nav":
            self.create_subscription(String, "/drone_vision/flight_request", self.on_fly_request, 10)

        self.phase = "takeoff" if self.sim else "wait"
        self.start = monotonic()      # for the timeout; birdie restarts it when the pilot arms
        self.phase_start = 0.0
        self.step = 0                 # index into the script
        self.hold_yaw = 0.0           # heading held for the whole flight
        self.thrust = 0.0             # last thrust sent, for the log
        self.hold_off = False         # set by the speed guard
        self.fast_s = 0.0             # how long the speed guard has seen high speed
        self.alt_started = False      # first height sample must not kick the derivative
        self.lock_logged = False
        self.last_tick = None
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
        # One wild sample is ignored. A reading that keeps coming is real, including a climb.
        if self.range_m is not None and abs(reading - self.range_m) > 0.40:
            self.range_rejects += 1
            if self.range_rejects < 3:
                return
        self.range_rejects = 0
        self.range_m, self.range_time = reading, now
        tilted = reading * cos(self.roll) * cos(self.pitch)
        if self.h_f is None:
            self.h_f = tilted
            self.filter_time = now
            self.height_gap = 0.0
            return
        dt = max(0.02, now - self.filter_time)
        self.filter_time = now
        delta = tilted - self.h_f
        # Follow a real climb. Do not snap the rest of the way after 0.2 s:
        # that step became a derivative spike and the thrust slammed to 34 percent.
        max_step = 2.0 * dt
        self.h_f += delta if abs(delta) <= max_step else copysign(max_step, delta)

    def on_duck(self, msg):
        """Latest duck lock from the camera page."""
        self.duck, self.duck_time = [float(v) for v in msg.data], monotonic()

    def on_imu(self, msg):
        """Roll, pitch, yaw from the IMU quaternion."""
        q = msg.orientation
        self.roll = atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        self.pitch = asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        self.yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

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
        """Run flow on a camera frame."""
        height = self.height()
        if height is None or (self.fly and self.phase != "script"):
            return  # flow only while flying, to keep CPU free
        now = monotonic()
        if now - self.last_frame < 1.0 / (FLOW_FPS * self.sim_speed.factor):
            return  # skip frames so flow sees about the real camera rate in sim time
        self.last_frame = now

        gray = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        if self.flow is None:
            self.start_flow(*gray.shape[::-1])
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        result = self.flow.update(gray, stamp, height, self.roll, self.pitch)
        self.result, self.result_time = result, now
        self.frames += 1

        if not self.fly:
            self.add_to_monitor(result, stamp)
        if RECORD_DIR:
            (Path(RECORD_DIR) / f"{self.frames:05d}.jpg").write_bytes(bytes(msg.data))
            with self.record.open("a") as f:
                f.write(f"{self.frames},{stamp:.4f},{height:.4f},{self.roll:.4f},{self.pitch:.4f},"
                        f"{int(result.valid)},{result.vx:.4f},{result.vy:.4f},"
                        f"{result.yaw_rate:.4f},{result.num_inliers}\n")

    def start_flow(self, width, height):
        self.flow = FlowEstimator(CameraModel.front(self.cfg["tilt_deg"], width, height))
        self.log(f"camera {width}x{height}, tilt {self.cfg['tilt_deg']} deg")
        if abs(width / height - CALIB_WIDTH / CALIB_HEIGHT) > 0.01:
            self.get_logger().warn(f"calibration is for {CALIB_WIDTH}x{CALIB_HEIGHT}; flow scale may be wrong")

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
        sim = f" | sim speed {speed:.2f}" if self.sim_clock else ""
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
        height = self.height()
        end = "land" if self.sim_clock else "descend"  # sim_nav lands with PX4 too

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
        if self.phase in ("takeoff", "offboard", "script") and now - self.start > self.cfg["timeout_s"]:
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
                asked = self.fly_request_time is not None and monotonic() - self.fly_request_time < 3.0
                if asked and not self.state.armed and (height is None or height < 0.1):
                    self.request("STABILIZED", arm=True)  # sim_nav: Fly to on the camera page
                elif self.state.mode not in ("", "STABILIZED"):
                    self.request("STABILIZED")
            if self.state.armed and not locked:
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
            self.fly_script(now, height, dt)
        elif self.phase == "land":  # sim: PX4 lands by itself
            self.request("AUTO.LAND")
        elif self.phase == "descend":  # birdie: low thrust until the pilot disarms
            self.send_setpoint(0.0, 0.0, None, dt, thrust=self.cfg["thrust"][0])

    def go_offboard(self, reason):
        self.hold_yaw = self.yaw
        self.go("offboard", f"{reason}, holding heading {self.hold_yaw:.2f} rad")

    def fly_script(self, now, height, dt):
        """Fly the current script step; move to the next one when its time is up."""
        roll, pitch, duration = self.cfg["script"][self.step]
        forward, yaw_rate = 0.0, 0.0
        if self.mission is not None:
            phase, yaw_cmd, yaw_rate, forward = self.mission.step(
                dt, height, self.yaw, self.duck, now - self.duck_time)
            if phase != self.mission_phase:
                self.log(f"mission {self.mission_phase} -> {phase}")
                self.mission_phase = phase
                self.hold_off = False
                self.fast_s = 0.0
            if phase == "land":
                if self.sim_clock:  # sim: PX4 lands and disarms by itself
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
            sim = f", sim speed {self.sim_speed.factor:.2f}" if self.sim_clock else ""
            raw = 0.0 if self.range_m is None else self.range_m
            feed = ""
            if self.alt_law is not None:
                feed = f", feedforward {self.alt_law.k:.2f}"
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
            if self.step == len(self.cfg["script"]):
                self.go("land" if self.sim_clock else "descend", "script finished")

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
                # Birdie: 42 to 50 percent at every height. 34 percent is the descent.
                thrust = self.alt_law.step(height, dt)
            elif height is None:
                thrust = self.cfg.get("takeoff_thrust", self.altitude._k)
            else:
                err = self.cfg.get("hold_m", HOLD_HEIGHT_M) - height
                # The first real height is not a sudden jump from zero error.
                if not self.alt_started:
                    self.altitude.err = err
                    self.alt_started = True
                    dt = 0.0
                thrust = self.altitude.step(err, dt)
        low, high = self.cfg["thrust"]
        self.thrust = min(high, max(low, thrust))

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

    def on_fly_request(self, msg):
        if msg.data == "fly":
            self.fly_request_time = monotonic()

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


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("-")]  # ignore ROS arguments
    if len(args) != 2 or args[0] not in PLATFORMS or args[1] not in ("monitor", "fly"):
        sys.exit(__doc__)
    cv2.setNumThreads(1)  # leave the other cores to PX4, the camera and the simulator
    rclpy.init()
    node = VelocityHoldNode(args[0], args[1] == "fly")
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
