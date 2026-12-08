"""Stand-ins for ROS and a crude birdie model, so the flight tests run on a laptop.

The ROS modules are replaced by small fakes, the clock is stepped by hand, and the drone is a
1-D vertical model (thrust x pack volts lifts it; the pack sags under load) plus a horizontal
model where a trim error makes it drift. Fitted to the 2026-12-05 hops, not a real simulator.
"""

import sys
import types
from math import atan2, cos, hypot, sin
from pathlib import Path

G = 9.81
HOVER_PRODUCT = 7.4   # thrust x pack volts that holds birdie up (2026-12-05 hops)
SAG_V = 3.4           # pack volts lost per unit of thrust (14.8 V rest -> 12.9 V at 0.56)


class Fields:
    """A message or request: any keyword becomes an attribute."""

    def __init__(self, **fields):
        self.__dict__.update(fields)


class Header(Fields):
    def __init__(self):
        super().__init__(stamp=Fields(sec=0, nanosec=0))


class AttitudeTarget(Fields):
    IGNORE_ROLL_RATE, IGNORE_PITCH_RATE, IGNORE_YAW_RATE = 1, 2, 4

    def __init__(self):
        super().__init__(header=Header(), type_mask=0, thrust=0.0,
                         orientation=Fields(x=0.0, y=0.0, z=0.0, w=1.0))


class State(Fields):
    def __init__(self):
        super().__init__(armed=False, mode="", system_status=3)


class Service:
    Request = Fields


class Future:
    def __init__(self, reply):
        self.reply = reply

    def add_done_callback(self, callback):
        callback(self)

    def result(self):
        return self.reply


class Client:
    def __init__(self):
        self.requests = []
        self.respond = None   # optional: request -> reply, set by Drone for the arming service

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.requests.append(request)
        reply = self.respond(request) if self.respond else Fields(results=[Fields(successful=True)])
        return Future(reply)


class Publisher:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


class Node:
    def __init__(self, name):
        self.fake_subs, self.fake_pubs, self.fake_clients, self.fake_timers = {}, {}, {}, []
        self.fake_log = []

    def create_subscription(self, kind, topic, callback, qos, **_):
        self.fake_subs[topic] = callback

    def create_publisher(self, kind, topic, qos):
        self.fake_pubs[topic] = Publisher()
        return self.fake_pubs[topic]

    def create_client(self, kind, name):
        self.fake_clients[name] = Client()
        return self.fake_clients[name]

    def create_timer(self, period, callback):
        self.fake_timers.append((period, callback))

    def get_logger(self):
        return Fields(info=self.fake_log.append, warn=self.fake_log.append, error=self.fake_log.append)

    def get_clock(self):
        return Fields(now=lambda: Fields(to_msg=lambda: Fields(sec=0, nanosec=0)))


def install():
    """Put the fakes in sys.modules (keeps fakes another test file already installed)."""
    if "rclpy" in sys.modules and not hasattr(sys.modules["rclpy"], "__file__"):
        return

    def module(name, **attrs):
        mod = types.ModuleType(name)
        mod.__dict__.update(attrs)
        sys.modules[name] = mod

    module("rclpy", init=lambda **_: None, ok=lambda: True, shutdown=lambda: None)
    module("rclpy.executors", ExternalShutdownException=type("ExternalShutdownException", (Exception,), {}))
    module("rclpy.node", Node=Node)
    module("rclpy.qos", QoSProfile=Fields, ReliabilityPolicy=Fields(BEST_EFFORT=1), qos_profile_sensor_data=object())
    module("mavros_msgs")
    module("mavros_msgs.msg", AttitudeTarget=AttitudeTarget, Mavlink=Fields, State=State, SysStatus=Fields)
    module("mavros_msgs.srv", CommandBool=Service, SetMode=Service)
    module("rcl_interfaces")
    module("rcl_interfaces.msg", Parameter=Fields, ParameterType=Fields(PARAMETER_DOUBLE=3), ParameterValue=Fields)
    module("rcl_interfaces.srv", SetParameters=Service)
    module("sensor_msgs")
    module("sensor_msgs.msg", CompressedImage=Fields, Imu=Fields, Range=Fields)
    module("std_msgs")
    module("std_msgs.msg", Float32MultiArray=Fields, String=Fields)


class Drone:
    """Steps a test node against the model. Call run(); read the results from the attributes."""

    def __init__(self, node_class, argv, log_dir, rest_v=16.0, trim=(0.0, 0.0), **sensor_faults):
        from drone_vision.velocity_hold import altitude_test, hold_test

        self.now = 1000.0
        mods = {altitude_test, hold_test} | {sys.modules[c.__module__] for c in node_class.__mro__
                                            if c.__module__.startswith("drone_vision")}
        for mod in mods:  # all read the clock
            mod.monotonic = lambda: self.now
        altitude_test.LOG_DIR = Path(log_dir)
        sys.argv = ["test", *argv]
        parser = sys.modules[node_class.__module__].make_parser()  # each test script has its own options
        self.node = node_class(altitude_test.parse_args(parser))
        self.node.state.mode = "STABILIZED"
        self.dt = 1.0 / altitude_test.RATE_HZ
        self.tick = next(cb for period, cb in self.node.fake_timers if abs(period - self.dt) < 1e-9)
        self.setpoints = self.node.fake_pubs["/mavros/setpoint_raw/attitude"].sent
        # Like PX4 on birdie: a plain disarm is refused in OFFBOARD (no "landed" there), accepted otherwise
        self.node.fake_clients["/mavros/cmd/arming"].respond = self.px4_arming

        self.rest_v, self.trim, self.faults = rest_v, trim, sensor_faults
        self.z = self.vz = self.thrust = 0.0          # vertical state; thrust lags the command
        self.x = self.y = self.vx = self.vy = 0.0     # horizontal state in the room, m and m/s
        self.yaw = self.yaw_rate = 0.0                # heading, rad (left positive), and its rate
        self.peak = 0.0
        self.touchdown_v = None
        self.disarmed_by_script = False
        self.phases = []
        self.hover_z = []                             # true height during the hover phase
        self.speeds = {"level": [], "hold": []}       # airborne speed samples by hold state

    def step_sensors(self, t):
        node = self.node
        node.on_sys(Fields(voltage_battery=int((self.rest_v - SAG_V * self.thrust) * 1000)))
        node.on_imu(Fields(orientation=Fields(x=0.0, y=0.0, z=sin(self.yaw / 2), w=cos(self.yaw / 2))))
        raw = self.z + 0.018
        if self.faults.get("stuck_at_zero_from", 1e9) <= t:
            raw = 0.0
        if self.faults.get("silent_from", 1e9) > t:
            node.on_range(Fields(range=raw if raw >= 0.04 else 0.0, min_range=0.04, max_range=4.0))

    def step_model(self):
        node = self.node
        on = node.state.mode == "OFFBOARD" and node.state.armed
        command = self.setpoints[-1].thrust if self.setpoints and on else 0.0
        self.thrust += (command - self.thrust) * min(1.0, self.dt / 0.1)   # motor lag
        lift = self.thrust * (self.rest_v - SAG_V * self.thrust) / HOVER_PRODUCT
        self.vz += (G * (lift - 1.0) - 0.5 * self.vz) * self.dt
        self.z += self.vz * self.dt
        if self.z <= 0.0:
            if self.touchdown_v is None and self.peak > 0.05 and node.phase == "land":
                self.touchdown_v = self.vz
            self.z, self.vz = 0.0, max(0.0, self.vz)
        self.peak = max(self.peak, self.z)
        if self.z > 0.03:  # tilt and yaw act only in the air
            # The heading follows the commanded one with a short lag
            target = getattr(node, "hold_yaw", 0.0)
            self.yaw_rate = (target - self.yaw) / 0.3
            self.yaw += self.yaw_rate * self.dt
            pitch = node.pitch_cmd + self.trim[0]
            roll = node.roll_cmd + self.trim[1]
            ax_b, ay_b = G * pitch, -G * roll      # nose down -> forward, right side down -> right (-y)
            c, s = cos(self.yaw), sin(self.yaw)
            self.vx += (c * ax_b - s * ay_b - 0.3 * self.vx) * self.dt
            self.vy += (s * ax_b + c * ay_b - 0.3 * self.vy) * self.dt
            self.x += self.vx * self.dt
            self.y += self.vy * self.dt
        else:
            self.vx = self.vy = self.yaw_rate = 0.0

    def body_velocity(self):
        """(forward, left) velocity in the drone's own frame, which is what the flow measures."""
        c, s = cos(self.yaw), sin(self.yaw)
        return c * self.vx + s * self.vy, -s * self.vx + c * self.vy

    def px4_arming(self, request):
        node = self.node
        if request.value is False and node.state.armed:
            if node.state.mode == "OFFBOARD":
                return Fields(success=False, result=4)   # denied: not landed
            node.state.armed = False
            self.disarmed_by_script = True
        return Fields(success=True, result=0)

    def run(self, seconds=45.0, arm_at=2.0, ctrl_c_at=None, camera=None):
        """Arm at arm_at; PX4 switches to whatever mode the script asks for."""
        node = self.node
        modes = node.fake_clients["/mavros/set_mode"].requests
        for i in range(int(seconds / self.dt)):
            self.now += self.dt
            t = i * self.dt
            if abs(t - arm_at) < self.dt / 2:
                node.state.armed = True
            if modes:
                node.state.mode = modes[-1].custom_mode
            self.step_sensors(t)
            if camera is not None:
                camera(self, t)
            if ctrl_c_at is not None and abs(t - ctrl_c_at) < self.dt / 2:
                node.land("Ctrl-C")
            self.tick()
            if not self.phases or self.phases[-1] != node.phase:
                self.phases.append(node.phase)
            if node.phase == "done":
                break
            self.step_model()
            if node.phase == "hover":
                self.hover_z.append(self.z)
            if node.phase in ("climb", "hover", "down") and self.z > 0.03:
                speed = (self.vx ** 2 + self.vy ** 2) ** 0.5
                self.speeds["hold" if getattr(node, "holding", False) else "level"].append(speed)
        return self

    def logged(self, text):
        return any(text in line for line in self.node.fake_log)


def flow_camera(valid=True, every=1, drop=0, blackout=None, bias=(0.0, 0.0)):
    """A 'camera' for Drone.run that reports the model's own velocity, like a perfect flow estimate.

    every: a new flow result only every N control ticks (6 = 0.3 s, like a slow Pi frame).
    drop: every Nth result is invalid.
    blackout: (start, end) in s with no flow results at all, like a frozen camera.
    bias: m/s added to the flow's velocity (forward, left), like real flow errors. With --lock the velocity
          comes from the keyframe position, which stays true, so the bias does not apply.
    """
    from drone_vision.velocity_hold.flow import FlowResult
    from drone_vision.velocity_hold.keyframe import KeyframeResult

    count = {"n": 0}

    def feed(drone, t):
        node = drone.node
        node.image_time = drone.now
        if node.flow is None:
            node.flow = object()   # floor mask "built"
        count["n"] += 1
        dark = blackout is not None and blackout[0] <= t < blackout[1]
        if drone.z >= 0.10 and count["n"] % every == 0 and not dark:  # the real flow needs 10 cm too
            ok = valid and not (drop and (count["n"] // every) % drop == 0)
            bvx, bvy = drone.body_velocity()
            if not node.args.lock:  # with --lock the speed comes from the keyframe position, so no flow bias
                bvx, bvy = bvx + bias[0], bvy + bias[1]
            node.result = FlowResult(ok, bvx, bvy, drone.yaw_rate, 150)
            node.result_time = drone.now
            node.add_distance(node.result, drone.now)
            if node.args.lock:  # a perfect keyframe position: the model's true spot, heading and velocity
                node.pose = KeyframeResult(ok, drone.x, drone.y, drone.yaw, ok, bvx, bvy, drone.yaw_rate, 150)
                node.pose_time = drone.now
    return feed


def duck_detector(duck_xy, half_fov=0.8, close_m=0.35, far_m=1.5, off_from=None):
    """A fake YOLO page: a duck on the floor at duck_xy (m, in the start heading), reported like the dashboard.

    Seen while within half_fov (rad) of the camera's heading; error_x from its direction (+ = right);
    box height grows as it gets nearer; code 3 (close) within close_m, 2 (too far) beyond far_m, else 1.
    off_from: time (s) after which the duck is never reported (hidden or lost).
    """
    def feed(drone, t):
        if off_from is not None and t >= off_from:
            return
        dx, dy = duck_xy[0] - drone.x, duck_xy[1] - drone.y
        rel = atan2(dy, dx) - drone.yaw
        rel = atan2(sin(rel), cos(rel))            # left of the nose is positive
        if abs(rel) > half_fov:
            return
        dist = hypot(dx, dy)
        error_x = -rel / half_fov
        code = 3.0 if dist < close_m else 2.0 if dist > far_m else 1.0
        if abs(error_x) > 0.95:
            code = 4.0
        box_h = min(1.0, 0.08 / max(dist, 0.05))
        drone.node.on_duck(Fields(data=[32.0, 0.9, 0.5 + error_x / 2, 0.6, error_x, 0.2, box_h * 0.8, box_h, code]))
    return feed
