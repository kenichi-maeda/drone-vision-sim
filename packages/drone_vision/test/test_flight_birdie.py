"""Drive the birdie flight script through a whole mission without ROS or a drone.

The ROS modules are replaced by small stand-ins, the clock is stepped by hand,
and the callbacks are called the way the executor would. This runs every line
that only runs once the pilot has armed: the blind-arm refusal, the OFFBOARD
handoff, the pack-voltage thrust scale, the circle, the approach, the descent,
and the flight trace.

Needs OpenCV. Run with pytest, or directly: python3 test/test_flight_birdie.py
"""

import json
import sys
import tempfile
import types
from pathlib import Path

try:
    import pytest
except ImportError:  # the dashboard venv has OpenCV and no pytest
    pytest = None

if pytest is not None:
    cv2 = pytest.importorskip("cv2")
else:
    import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


class Fields:
    """A message or request: any keyword becomes an attribute."""

    def __init__(self, **fields):
        self.__dict__.update(fields)


class Stamp(Fields):
    def __init__(self):
        super().__init__(sec=0, nanosec=0)


class Header(Fields):
    def __init__(self):
        super().__init__(stamp=Stamp())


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
    def add_done_callback(self, callback):
        callback(self)

    def result(self):
        return Fields(results=[Fields(successful=True)])


class Client:
    def __init__(self):
        self.requests = []

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.requests.append(request)
        return Future()


class Publisher:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


class Node:
    clock = 0.0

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
        nanoseconds = int(Node.clock * 1e9)
        return Fields(now=lambda: Fields(nanoseconds=nanoseconds, to_msg=Stamp))


def install_fake_ros():
    def module(name, **attrs):
        mod = types.ModuleType(name)
        mod.__dict__.update(attrs)
        sys.modules[name] = mod
        return mod

    module("rclpy", init=lambda: None, ok=lambda: True, shutdown=lambda: None)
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
    module("std_msgs.msg", Float32MultiArray=Fields)


install_fake_ros()
from drone_vision.velocity_hold import flight  # noqa: E402

DT = 1.0 / flight.RATE_HZ


def floor_jpegs():
    """Two frames of a textured floor, the second shifted a few pixels."""
    rng = np.random.default_rng(7)
    small = rng.integers(0, 255, (80, 60), dtype=np.uint8)
    base = cv2.resize(small, (480, 640), interpolation=cv2.INTER_CUBIC)
    frames = []
    for shift in (0, 3):
        ok, buf = cv2.imencode(".jpg", np.roll(base, shift, axis=0))
        assert ok
        frames.append(buf.tobytes())
    return frames


JPEGS = floor_jpegs()


class Rig:
    """One flight script with a hand-stepped clock and hand-fed sensors."""

    def __init__(self):
        self.now = 1000.0
        flight.monotonic = lambda: self.now
        self.trace = Path(tempfile.mkdtemp()) / "hold.jsonl"
        flight.TRACE_FILE = str(self.trace)
        self.node = flight.VelocityHoldNode("birdie", True)
        self.tick = next(cb for period, cb in self.node.fake_timers if abs(period - DT) < 1e-9)
        self.setpoints = self.node.fake_pubs["/mavros/setpoint_raw/attitude"].sent
        self.frame = 0
        self.thrusts = []

    def run(self, seconds, height=None, camera=True, duck=None, volts=None):
        """Step the clock. Each step feeds the sensors, then ticks the controller."""
        node = self.node
        flight.monotonic = lambda: self.now  # two rigs in one test each keep their own clock
        for _ in range(int(round(seconds / DT))):
            self.now += DT
            Node.clock = self.now
            if camera:
                self.frame += 1
                msg = Fields(data=JPEGS[self.frame % 2], header=Header())
                msg.header.stamp.sec = int(self.now)
                msg.header.stamp.nanosec = int((self.now % 1) * 1e9)
                node.on_image(msg)
            if height is not None:
                node.on_range(Fields(range=height, min_range=0.02, max_range=4.0))
            if volts is not None:
                node.on_pack(Fields(voltage_battery=int(volts * 1000)))
            if duck is not None:
                error, code = duck
                node.on_duck(Fields(data=[0.0, 0.0, 0.0, 0.0, error, 0.0, 0.1, 0.1, float(code)]))
            sent = len(self.setpoints)
            self.tick()
            if len(self.setpoints) > sent:
                self.thrusts.append(self.setpoints[-1].thrust)
            node.yaw = node.hold_yaw  # the aircraft follows the commanded heading

    def modes_requested(self):
        return [r.custom_mode for r in self.node.fake_clients["/mavros/set_mode"].requests]

    def logged(self, text):
        return any(text in line for line in self.node.fake_log)

    def arm(self):
        self.node.state.armed, self.node.state.mode = True, "STABILIZED"

    def disarm(self):
        self.node.state.armed = False

    def to_hover(self, volts=16.4):
        """Camera up, arm, OFFBOARD accepted, then a steady 0.30 m."""
        self.run(1.0, volts=volts)
        self.arm()
        self.run(1.5, volts=volts)
        assert "OFFBOARD" in self.modes_requested()
        self.node.state.mode = "OFFBOARD"
        self.run(0.2, height=0.10, volts=volts)
        assert self.node.phase == "script"
        for height in (0.15, 0.22, 0.28):
            self.run(0.3, height=height, volts=volts)


def test_arm_without_a_picture_is_refused_until_disarmed():
    rig = Rig()
    rig.arm()
    rig.run(3.0, camera=False)
    assert rig.node.phase == "wait"
    assert rig.setpoints == []
    assert "OFFBOARD" not in rig.modes_requested()
    assert rig.logged("No camera picture. Not taking off. Disarm.")

    rig.run(2.0, camera=True)  # the picture comes back while still armed
    assert rig.node.phase == "wait"
    assert rig.setpoints == []

    rig.disarm()
    rig.run(0.5)
    rig.arm()
    rig.run(0.2)
    assert rig.node.phase == "offboard"


def test_arm_with_a_picture_waits_out_the_spool_up_then_asks_for_offboard():
    rig = Rig()
    rig.run(1.0, volts=16.4)
    rig.arm()
    rig.run(1.0, volts=16.4)
    assert rig.node.phase == "offboard"
    assert len(rig.setpoints) >= 19  # level setpoints stream before the mode change
    assert "OFFBOARD" not in rig.modes_requested()
    rig.run(0.5, volts=16.4)
    assert "OFFBOARD" in rig.modes_requested()


def test_whole_mission_settle_circle_lock_approach_land():
    rig = Rig()
    rig.to_hover()
    rig.run(1.0, height=0.30, volts=15.0)
    assert rig.node.mission_phase == "hover"
    rig.run(1.2, height=0.30, volts=15.0)
    assert rig.node.mission_phase == "circle"  # settled 1.5 s near 0.30 m, well before 8 s

    heading = rig.node.hold_yaw
    rig.run(1.0, height=0.30, volts=14.8)
    assert rig.node.hold_yaw != heading  # the circle turns the held heading

    rig.run(1.0, height=0.30, volts=14.8, duck=(0.05, 1))
    assert rig.node.mission_phase == "approach"
    locked = rig.node.hold_yaw
    rig.run(1.0, height=0.30, volts=14.8, duck=(0.05, 1))
    assert rig.node.hold_yaw == locked  # heading stays on the duck while it flies in

    rig.run(0.2, height=0.30, volts=14.8, duck=(0.05, 3))
    assert rig.node.phase == "descend"
    assert rig.logged("duck is close")
    assert rig.setpoints[-1].thrust == flight.PLATFORMS["birdie"]["thrust"][0]

    rig.disarm()
    rig.run(0.2)
    assert rig.node.phase == "wait"
    assert rig.node.mission.phase == "hover"

    low, high = flight.PLATFORMS["birdie"]["thrust"]
    assert all(low <= thrust <= high for thrust in rig.thrusts)

    rows = [json.loads(line) for line in rig.trace.read_text().splitlines()]
    assert {"wait", "offboard", "script", "descend"} <= {row["phase"] for row in rows}
    assert any(row["mission"] == "approach" and row["duck"] == 1 for row in rows)


def test_sagging_pack_gets_more_thrust_and_never_more_than_the_cap():
    low_pack, full_pack = Rig(), Rig()
    low_pack.to_hover(volts=14.1)
    full_pack.to_hover(volts=16.4)
    low_pack.run(2.0, height=0.12, volts=14.1)   # sinking, so the law is at its 50 percent
    full_pack.run(2.0, height=0.12, volts=16.4)
    low, full = low_pack.setpoints[-1].thrust, full_pack.setpoints[-1].thrust
    assert 0.515 < low <= 0.56
    assert full < 0.46
    # The same lift on both packs: thrust times voltage is 7.35.
    assert abs(low * 14.1 - 7.35) < 0.02
    assert abs(full * 16.4 - 0.50 * 0.90 * 16.4) < 0.02


def test_full_circle_without_a_duck_lands():
    rig = Rig()
    rig.to_hover()
    rig.run(20.0, height=0.30, volts=15.0)
    assert rig.node.phase == "descend"
    assert rig.logged("full circle and no duck")


def test_picture_lost_in_flight_comes_down():
    rig = Rig()
    rig.to_hover()
    rig.run(1.0, height=0.30, volts=15.0)
    rig.run(1.5, height=0.30, volts=15.0, camera=False)
    assert rig.node.phase == "script"  # under two seconds is ridden out
    rig.run(1.0, height=0.30, volts=15.0, camera=False)
    assert rig.node.phase == "descend"
    assert rig.logged("camera picture stopped")


def test_a_broken_trace_does_not_stop_the_flight():
    rig = Rig()
    rig.to_hover()
    rig.node.trace.close()  # every later write raises
    rig.run(1.5, height=0.30, volts=15.0)
    assert rig.node.phase == "script"
    assert rig.node.trace is None
    assert rig.logged("flight trace stopped")


if __name__ == "__main__":
    failed = 0
    for name, test in sorted(globals().items()):
        if name.startswith("test_") and callable(test):
            try:
                test()
                print("ok  ", name)
            except Exception:  # noqa: BLE001 - report every failure
                failed += 1
                import traceback
                print("FAIL", name)
                traceback.print_exc()
    sys.exit(1 if failed else 0)
