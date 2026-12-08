"""Altitude PID test on birdie: slow climb, short hover, controlled landing. Level, no camera.

Usage (inside ros2-mavros):
  python3 -m drone_vision.velocity_hold.altitude_test [--K 0.49] [--Kp 0.15] [--Ki 0.08] [--Kd 0.05]
      [--height 0.25] [--hover 5] [--takeoff 0.52] [--max 0.53] [--no-volt-scale] [--min-pack 15.2]

Height comes from the bottom ToF only. It never arms: the pilot arms from Mission Control,
and Space disarms. Every ending (done, height lost, too high, tilted) is the same slow
landing; once the height sensor reads the floor it asks PX4 to disarm. Each run writes a
CSV to /tmp/alt-test/.
"""

import argparse
import os
import time
from math import asin, atan2, cos, sin
from pathlib import Path
from time import monotonic

import rclpy
from mavros_msgs.msg import AttitudeTarget, State, SysStatus
from mavros_msgs.srv import CommandBool, SetMode
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, Range

from drone_vision.velocity_hold.control import PID, VoltageScale

ROBOT = os.environ.get("VEHICLE_NAME") or "birdie"  # set but empty in birdie's ros2-mavros
LOG_DIR = Path("/tmp/alt-test")

RATE_HZ = 20.0
MIN_THRUST = 0.34         # where the landing ramp ends
MAX_SENT = 0.56           # hard cap after the voltage scale (same as flight.py)
FLOOR_M = 0.05            # the height node reads 0 below 4 cm; also the bottom of the descent
CLIMB_MPS = 0.10          # how fast the target rises
SINK_MPS = 0.08           # how fast the target falls
NO_HEIGHT_S = 2.0         # height lost this long in flight -> land
RAMP_START = 0.40         # takeoff thrust ramps up from here...
RAMP_PER_S = 0.04         # ...slowly, so liftoff comes just above hover thrust
SLEW_PER_S = 0.5          # thrust never changes faster than this
I_LIMIT = 0.08            # most thrust the integral may add or remove (covers a wrong K)
CEILING_ABOVE_M = 0.20    # higher than target + this -> come down
MAX_TILT_RAD = 0.35       # about 20 deg of roll or pitch -> land
LAND_BELOW_K = 0.02       # landing starts this far under K...
LAND_PER_S = 0.03         # ...and ramps down at this rate to MIN_THRUST
SATURATED_S = 3.0         # thrust at its cap this long -> land (pack too weak for the target)
# rad (pitch nose-down, roll right-down): learned by the velocity hold over 7 flights on 2026-12-06 (0.013, 0.018),
# then tuned over three trimmed flights on 2026-12-07 by the liftoff drift: pitch 0.012-0.013 slid backward,
# 0.015 slightly forward; more roll slid further right (0.018 most, 0.012-0.013 least)
TRIM_MEASURED = (0.014, 0.011)  # roll 0.012 -> 0.011 after slight right drifts at startup (2026-12-07)
TRIM_MAX = 0.05           # rad: no trim leans further than the hold's tilt limit
LIFTOFF_PITCH = 0.003     # rad extra nose-down while low: trimmed takeoffs still slid backward (2026-12-07)
LIFTOFF_HEIGHT_M = 0.12   # the extra stops above this height (the flow can see from 0.10 m)
USE_ATTITUDE_ONLY = (AttitudeTarget.IGNORE_ROLL_RATE | AttitudeTarget.IGNORE_PITCH_RATE
                     | AttitudeTarget.IGNORE_YAW_RATE)


def quaternion(roll, pitch, yaw):
    """(x, y, z, w) from roll, pitch, yaw in rad."""
    cr, sr = cos(roll / 2), sin(roll / 2)
    cp, sp = cos(pitch / 2), sin(pitch / 2)
    cy, sy = cos(yaw / 2), sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


class AltitudeTest(Node):
    """wait -> offboard -> climb -> hover -> down -> land -> done (any problem jumps to land)"""

    def __init__(self, args):
        super().__init__("altitude_test")
        self.args = args
        self.pid = PID(args.Kp, args.Ki, args.Kd, args.K, out_min=MIN_THRUST, out_max=args.max)
        self.pack = VoltageScale()

        self.state = State()
        self.raw = self.height_m = None
        self.raw_time = self.height_time = self.held_since = 0.0
        self.roll = self.pitch = self.yaw = 0.0

        self.phase, self.phase_start = "wait", monotonic()
        self.armed_at = self.hold_yaw = 0.0
        self.target = FLOOR_M
        self.flying = False       # a height reading has arrived since OFFBOARD
        self.cmd = RAMP_START     # thrust before the voltage scale, slew-limited
        self.roll_cmd = self.pitch_cmd = 0.0
        self.trim_pitch, self.trim_roll = trim_values(args.trim)
        self.liftoff_pitch = (LIFTOFF_PITCH if args.liftoff_pitch is None else args.liftoff_pitch) \
            if args.trim is not None else 0.0
        self.land_from = MIN_THRUST
        self.thrust = 0.0
        self.saturated_since = None
        self.on_floor_since = None  # landing: the sensor has read the floor since then
        self.seen_disarmed = False  # only an arm that happens while this script waits starts a flight
        self.warned_armed = False
        self.last_disarm = 0.0
        self.asked_stabilized = False
        self.last_tick = None
        self.last_print = self.last_request = 0.0

        LOG_DIR.mkdir(parents=True, exist_ok=True)
        self.csv = LOG_DIR / f"alt-{time.strftime('%Y%m%d-%H%M%S')}.csv"
        self.csv.write_text(f"# {vars(args)}\n"
                            "t,phase,target,height,raw,thrust,p,i,d,pack,scale,mode,armed\n")

        sensor = qos_profile_sensor_data
        self.create_subscription(State, "/mavros/state", self.on_state, 10)
        self.create_subscription(Range, f"/{ROBOT}/altitude_node/altitude", self.on_range, sensor)
        self.create_subscription(Imu, "/mavros/imu/data", self.on_imu, sensor)
        self.create_subscription(SysStatus, "/mavros/sys_status", self.on_sys, 10)

        best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.setpoint_pub = self.create_publisher(AttitudeTarget, "/mavros/setpoint_raw/attitude", best_effort)
        self.set_mode = self.create_client(SetMode, "/mavros/set_mode")
        self.arming = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.params = self.create_client(SetParameters, "/mavros/setpoint_raw/set_parameters")
        self.thrust_scaling_ok = self.params_pending = False
        self.create_timer(1.0, self.set_thrust_scaling)
        self.create_timer(1.0 / RATE_HZ, self.tick)

        self.log(f"altitude test {vars(args)}, height from /{ROBOT}/altitude_node/altitude, log {self.csv}")
        if self.trim_pitch or self.trim_roll:
            self.log(f"trim: pitch {self.trim_pitch:+.3f} rad (nose down +), roll {self.trim_roll:+.3f} rad (right down +)")
        if self.liftoff_pitch:
            self.log(f"takeoff nudge: {self.liftoff_pitch:+.3f} rad extra nose-down until {LIFTOFF_HEIGHT_M:.2f} m")
        self.log("Waiting for the pilot to arm. The raw height should change if the drone is lifted.")

    def log(self, text):
        self.get_logger().info(text)

    # --- sensors -----------------------------------------------------------------

    def on_state(self, msg):
        self.state = msg

    def on_sys(self, msg):
        self.pack.add(msg.voltage_battery / 1000.0, monotonic())

    def on_imu(self, msg):
        q = msg.orientation
        self.roll = atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        self.pitch = asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        self.yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def on_range(self, msg):
        """Tilt-corrected height. A jump faster than the drone can move is held back for up to 0.5 s."""
        now = monotonic()
        self.raw, self.raw_time = msg.range, now  # the node publishes 0 on the floor, so this proves the sensor works
        if not max(FLOOR_M, msg.min_range) <= msg.range <= msg.max_range:
            return
        h = msg.range * cos(self.roll) * cos(self.pitch)
        gap = now - self.height_time
        if self.height_m is not None and gap < 1.0 and abs(h - self.height_m) > 0.05 + 1.0 * gap:
            self.held_since = self.held_since or now
            if now - self.held_since < 0.5:
                return
        self.held_since = 0.0
        self.height_m, self.height_time = h, now

    def height(self):
        """Height in m, or None without a reading in the last second."""
        if self.height_m is None or monotonic() - self.height_time > 1.0:
            return None
        return self.height_m

    # --- flight --------------------------------------------------------------------

    def tick(self):
        now = monotonic()
        dt = 0.0 if self.last_tick is None else now - self.last_tick
        self.last_tick = now
        height = self.height()
        a = self.args

        if self.phase not in ("wait", "done") and not self.state.armed:
            self.go("done", "disarmed")
            return

        if self.phase == "wait":
            if not self.seen_disarmed:
                if self.state.mode and not self.state.armed:
                    self.seen_disarmed = True
                elif self.state.armed and not self.warned_armed:
                    self.warned_armed = True
                    self.log("The drone is already armed. Disarm it first; this script only flies an arm it sees.")
                return
            if self.state.armed:
                self.armed_at, self.hold_yaw = now, self.yaw
                if now - self.raw_time > 0.5:
                    self.go("refused", "no height sensor messages. Not taking off. Disarm.")
                elif (self.pack.volts or 0.0) < a.min_pack:
                    self.go("refused", f"pack {self.pack.volts or 0:.2f} V is under {a.min_pack:.1f} V. "
                                       "Not taking off. Disarm and charge or swap it.")
                elif height is not None:
                    self.go("refused", f"not on the floor ({height:.2f} m). Not taking off. Disarm.")
                elif reason := self.not_ready(now):
                    self.go("refused", f"{reason}. Not taking off. Disarm.")
                else:
                    self.go("offboard", f"armed by the pilot, holding heading {self.hold_yaw:.2f} rad")
            elif now - self.last_print > 1.0:
                self.last_print = now
                raw = "--" if self.raw is None else f"{self.raw:.3f}"
                self.log(f"waiting: raw height {raw} m, pack {self.pack.volts or 0:.2f} V "
                         f"(need {a.min_pack:.1f}), {self.state.mode or 'no mode'}")
            return
        if self.phase == "refused":  # never asked for OFFBOARD, so the motors stay at idle
            return

        if self.phase == "offboard":
            if now - self.armed_at > 1.2:  # wait out PX4's 1 s motor spool-up
                self.request("OFFBOARD")
            if self.state.mode == "OFFBOARD":
                self.go("climb", "OFFBOARD confirmed")
        elif self.phase == "climb":
            if self.flying:  # the target starts rising only after liftoff
                self.target = min(a.height, self.target + CLIMB_MPS * dt)
            if self.target >= a.height and self.flying:
                self.go("hover", f"target {a.height:.2f} m reached")
        elif self.phase == "hover":
            if now - self.phase_start > a.hover:
                self.go("down", f"hovered {a.hover:.0f} s")
        elif self.phase == "down":
            self.target = max(FLOOR_M, self.target - SINK_MPS * dt)
            if self.target <= FLOOR_M or (height is not None and height < 0.10):
                self.land("near the floor")

        if self.phase in ("climb", "hover", "down"):
            self.check_safety(now, height)
        elif self.phase == "land":
            self.disarm_when_down(now)

        desired = self.command(height, dt)
        step = SLEW_PER_S * dt
        self.cmd = min(self.cmd + step, max(self.cmd - step, desired))
        self.roll_cmd, self.pitch_cmd = self.attitude(now, height, dt)
        self.send(self.cmd)
        self.record(now, height)

    def attitude(self, now, height, dt):
        """Roll and pitch to send: the trim (level without --trim). hold_test adds its correction."""
        return self.trim_roll, self.base_pitch(height)

    def base_pitch(self, height):
        """Trim pitch, plus the takeoff nudge while the drone is still low (only with --trim)."""
        low = self.phase in ("offboard", "climb") and (height is None or height < LIFTOFF_HEIGHT_M)
        return self.trim_pitch + (self.liftoff_pitch if low else 0.0)

    def not_ready(self, now):
        """A reason to refuse takeoff, or None. hold_test adds the camera check."""

    def check_safety(self, now, height):
        """Problems end the flight: with a height, the PID brings it down; without one, the slow landing."""
        ramp_s = (self.args.takeoff - RAMP_START) / RAMP_PER_S
        if not self.flying and now - self.phase_start > ramp_s + 1.0:
            self.land("no height reading after the takeoff ramp")
        elif self.flying and now - self.height_time > NO_HEIGHT_S:
            self.land(f"height reading lost for {NO_HEIGHT_S:.0f} s")
        elif max(abs(self.roll), abs(self.pitch)) > MAX_TILT_RAD:
            self.land(f"tilted: roll {self.roll:+.2f} pitch {self.pitch:+.2f} rad")
        elif self.saturated_since is not None and now - self.saturated_since > SATURATED_S:
            self.land(f"thrust at its cap for {SATURATED_S:.0f} s: pack too weak for {self.args.height:.2f} m")
        elif self.phase != "down" and height is not None and height > self.args.height + CEILING_ABOVE_M:
            self.target = min(self.target, height)
            self.go("down", f"too high: {height:.2f} m, coming down")

    def land(self, reason):
        """Start just under K and ramp down, so the drone sinks instead of dropping."""
        if self.phase == "land":
            return
        self.land_from = min(self.cmd, self.pid._k - LAND_BELOW_K)
        self.cmd = self.land_from
        self.go("land", reason)

    def command(self, height, dt):
        """Thrust before the voltage scale: takeoff ramp, then the PID, then the landing ramp."""
        if self.phase == "land":
            if self.on_floor_since is not None and monotonic() - self.on_floor_since > 0.5:
                return 0.0  # steadily reading the floor: motors to idle, then the disarm request
            return max(MIN_THRUST, self.land_from - LAND_PER_S * (monotonic() - self.phase_start))
        if self.phase == "offboard" or height is None:
            if self.flying:
                return self.pid._k
            ramp = RAMP_START + RAMP_PER_S * (monotonic() - self.phase_start) if self.phase == "climb" else RAMP_START
            return min(self.args.takeoff, ramp)
        err = self.target - height
        limit = I_LIMIT / self.pid._i if self.pid._i > 0 else 0.0
        if not self.flying:  # first height: hand over from the ramp without a jump
            self.flying = True
            self.pid.reset()
            self.pid.err = err  # no derivative kick
            if limit:  # start the integral at the thrust that just lifted the drone
                self.pid.e_int = min(limit, max(-limit, (self.cmd - self.pid._k) / self.pid._i))
            dt = 0.0
            self.log(f"first height {height:.2f} m at thrust {self.cmd:.3f}, PID on")
        e_int = self.pid.e_int
        thrust = self.pid.step(err, dt)
        # No windup: while thrust is at a cap, the integral may only move away from it
        at_top = thrust >= self.pid.out_max - 0.002 or thrust * self.pack.scale >= MAX_SENT - 0.002
        at_bottom = thrust <= self.pid.out_min + 0.002
        if (at_top and err > 0) or (at_bottom and err < 0):
            self.pid.e_int = e_int
        self.pid.e_int = min(limit, max(-limit, self.pid.e_int))
        self.saturated_since = (self.saturated_since or monotonic()) if at_top else None
        return thrust

    def send(self, thrust):
        scale = 1.0 if self.args.no_volt_scale else self.pack.scale
        floor = 0.0 if self.on_floor_since is not None and self.phase == "land" else MIN_THRUST
        self.thrust = min(MAX_SENT, max(floor, thrust * scale))
        msg = AttitudeTarget()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.type_mask = USE_ATTITUDE_ONLY
        o = msg.orientation
        o.x, o.y, o.z, o.w = quaternion(self.roll_cmd, self.pitch_cmd, self.hold_yaw)
        msg.thrust = float(self.thrust)
        self.setpoint_pub.publish(msg)

    def record(self, now, height):
        """One CSV line per tick, a printed line twice a second."""
        p = self.pid
        h = "" if height is None else f"{height:.3f}"
        raw = "" if self.raw is None else f"{self.raw:.3f}"
        volts = self.pack.volts or 0.0
        with self.csv.open("a") as f:
            f.write(f"{now:.3f},{self.phase},{self.target:.3f},{h},{raw},{self.thrust:.3f},"
                    f"{p._p * p.err:.4f},{p._i * p.e_int:.4f},{p._d * p.e_der:.4f},"
                    f"{volts:.2f},{self.pack.scale:.3f},{self.state.mode},{int(self.state.armed)}\n")
        if now - self.last_print > 0.5:
            self.last_print = now
            self.log(f"{self.phase}: target {self.target:.2f} height {h or '--'} m, "
                     f"thrust {self.thrust:.3f}, pack {volts:.1f} V x{self.pack.scale:.2f}, {self.state.mode}")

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

    def disarm_when_down(self, now):
        """On the floor: thrust 0 after 0.5 s of floor readings, STABILIZED after 1.5 s, disarm request after 2 s.

        PX4 ignored a plain disarm in OFFBOARD on birdie (2026-12-06): with no altitude estimate its
        land detector never says "landed" there. In STABILIZED with Mission Control's throttle at 0 it
        does, and PX4 may even disarm by itself. Without fresh readings (e.g. the sensor died) it never
        disarms; the pilot does.
        """
        reading_floor = now - self.raw_time < 0.3 and self.raw is not None and self.raw < FLOOR_M
        # Only trust "floor" if the last real height was already low: a sensor stuck at 0 mid-air must not cut thrust
        came_down = self.height_m is not None and self.height_m < 0.12
        if not (reading_floor and came_down):
            self.on_floor_since = None
            return
        self.on_floor_since = self.on_floor_since or now
        down_s = now - self.on_floor_since  # thrust drops to 0 after 0.5 s (see command)
        if down_s > 1.5 and self.state.mode != "STABILIZED":
            if not self.asked_stabilized:
                self.asked_stabilized = True
                self.log("on the floor: switching to STABILIZED so PX4 sees the landing")
            self.request("STABILIZED")
        if down_s > 2.0 and now - self.last_disarm > 1.0 and self.arming.service_is_ready():
            self.last_disarm = now
            self.log(f"on the floor ({self.state.mode}): asking PX4 to disarm (pilot: Space if it stays armed)")
            self.arming.call_async(CommandBool.Request(value=False)).add_done_callback(self.on_disarm_reply)

    def on_disarm_reply(self, future):
        """Log PX4's answer, so a refused disarm shows up in the terminal."""
        reply = future.result()
        if reply is not None and getattr(reply, "success", False):
            self.log("PX4 accepted the disarm")
        else:
            self.log(f"PX4 refused the disarm (result {getattr(reply, 'result', '?')}); retrying")

    def request(self, mode):
        """Ask for a mode at most once a second until PX4 confirms."""
        now = monotonic()
        if now - self.last_request > 1.0 and self.state.mode != mode and self.set_mode.service_is_ready():
            self.last_request = now
            self.set_mode.call_async(SetMode.Request(custom_mode=mode))

    def go(self, phase, reason):
        self.log(f"{self.phase} -> {phase}: {reason}")
        self.phase, self.phase_start = phase, monotonic()


def trim_values(trim):
    """(pitch, roll) in rad from --trim: none -> no trim, no numbers -> the measured trim, two numbers -> those."""
    if not trim and trim is not None:
        pitch, roll = TRIM_MEASURED
    elif trim is None:
        pitch, roll = 0.0, 0.0
    elif len(trim) == 2:
        pitch, roll = trim
    else:
        raise SystemExit("--trim takes no numbers (the measured trim) or two: PITCH ROLL in rad")
    return (max(-TRIM_MAX, min(TRIM_MAX, pitch)), max(-TRIM_MAX, min(TRIM_MAX, roll)))


def make_parser(description="Altitude PID test: climb, hover, come down."):
    # K 0.49: hops on 2026-12-03 held 0.30 m at thrust x pack volts of about 7.2 (0.49 at 14.7 V).
    # Ceiling 0.53 as in BirdieAltitude. The gains held the target in a crude model for hover 0.45-0.51.
    p = argparse.ArgumentParser(description=description)
    p.add_argument("--K", type=float, default=0.49, help="hover thrust guess at 14.7 V (feedforward)")
    p.add_argument("--Kp", type=float, default=0.15)
    p.add_argument("--Ki", type=float, default=0.08)
    p.add_argument("--Kd", type=float, default=0.05)  # 0.12 turned ToF jitter into +-0.2 thrust swings
    p.add_argument("--height", type=float, default=0.25, help="hover height in m")
    p.add_argument("--hover", type=float, default=5.0, help="hover time in s")
    p.add_argument("--takeoff", type=float, default=0.52, help="top of the takeoff ramp, until the first height")
    p.add_argument("--max", type=float, default=0.53, help="PID thrust ceiling, before the voltage scale")
    p.add_argument("--no-volt-scale", action="store_true", help="send thrust without the pack-voltage scale")
    p.add_argument("--min-pack", type=float, default=15.2, help="refuse takeoff below this resting pack voltage")
    p.add_argument("--trim", nargs="*", type=float, metavar="PITCH ROLL",
                   help="lean from arming on, rad: alone = measured (+0.014 pitch, +0.011 roll), or two numbers")
    p.add_argument("--liftoff-pitch", type=float, default=None,
                   help="with --trim: extra nose-down below 0.12 m during takeoff, rad (default 0.003, 0 = off)")
    return p


def parse_args(parser=None):
    args, _ = (parser or make_parser()).parse_known_args()  # ignore ROS arguments
    return args


def run(node_class, args):
    """Spin a test node. Ctrl-C in flight starts the slow landing; a second one (or one on the ground) exits."""
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # we handle Ctrl-C ourselves
    node = node_class(args)
    landing_requested = False
    try:
        while rclpy.ok() and node.phase != "done":
            try:
                rclpy.spin_once(node, timeout_sec=0.1)
            except KeyboardInterrupt:
                if landing_requested or node.phase in ("wait", "refused"):
                    break
                landing_requested = True
                node.land("Ctrl-C")
                node.log("Landing. Press Ctrl-C again to stop the script now (only on the ground).")
    except ExternalShutdownException:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    run(AltitudeTest, parse_args())


if __name__ == "__main__":
    main()
