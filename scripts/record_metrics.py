#!/usr/bin/env python3
"""Read-only flight recorder for birdie. It publishes nothing and does not touch the camera.

Runs inside ros2-mavros and appends JSON lines to /tmp/birdie-metrics/flight.jsonl.

It records what only the flight controller knows: the thrust PX4 accepted, the
motor outputs, the pack, the mode, and PX4's text. Height, attitude, the
commands, and the duck lock are in the flight script's own trace,
/tmp/birdie-metrics/hold.jsonl, at 10 Hz.

The first version also subscribed to the IMU, the height, and the stick, and
used about 40 percent of a core on a Pi that was already full. Most of that
was the cost of waking up for each message, not of writing it, so those
subscriptions are gone. The two 10 Hz topics arrive as raw bytes and only
the kept samples are decoded. The file is flushed once a second.
"""

import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from mavros_msgs.msg import AttitudeTarget, RCOut, State, StatusText, SysStatus
from sensor_msgs.msg import BatteryState, Range

OUT = "/tmp/birdie-metrics/flight.jsonl"
RELIABLE = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=20,
)
# Seconds between kept samples: (in flight, on the ground).
GAPS = {
    "target": (0.09, 0.5),
    "motors": (0.09, 0.5),
    "left": (0.25, 1.0),
    "right": (0.25, 1.0),
}
FLYING_HOLD_S = 3.0  # keep the flight rate this long after the motors stop


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def quat(q):
    return [q.x, q.y, q.z, q.w]


def vec(v):
    return [v.x, v.y, v.z]


class Recorder(Node):
    def __init__(self):
        super().__init__("flight_metrics")
        self.file = open(OUT, "a", buffering=1 << 16)
        self.counts = {}
        self.last = {}
        self.armed = False
        self.flying_until = 0.0
        self.create_timer(1.0, self.file.flush)
        self.create_timer(5.0, self.heartbeat)
        sensor = qos_profile_sensor_data
        for side in ("left", "right"):
            self.sampled(Range, f"/birdie/{side}_tof_driver_node/range", side, self.range, sensor)
        self.sampled(AttitudeTarget, "/mavros/setpoint_raw/target_attitude", "target", self.attitude, RELIABLE)
        self.create_subscription(RCOut, "/mavros/rc/out", self.rc_out, sensor)
        self.create_subscription(BatteryState, "/mavros/battery", self.battery, RELIABLE)
        self.create_subscription(State, "/mavros/state", self.state, RELIABLE)
        self.create_subscription(StatusText, "/mavros/statustext/recv", self.text, RELIABLE)
        self.create_subscription(SysStatus, "/mavros/sys_status", self.sys, RELIABLE)
        print("READY", flush=True)

    def sampled(self, kind, topic, name, fields, qos):
        """Subscribe to raw bytes and decode only the samples that are kept."""
        def on_raw(raw):
            if self.due(name):
                self.write(name, fields(deserialize_message(raw, kind)))
        self.create_subscription(kind, topic, on_raw, qos, raw=True)

    def due(self, name):
        now = time.monotonic()
        flying = self.armed or now < self.flying_until
        gap = GAPS[name][0 if flying else 1]
        if now - self.last.get(name, 0.0) < gap:
            return False
        self.last[name] = now
        return True

    def write(self, topic, fields):
        fields["topic"] = topic
        fields["t"] = time.time()
        self.file.write(json.dumps(fields, separators=(",", ":")) + "\n")
        self.counts[topic] = self.counts.get(topic, 0) + 1

    def heartbeat(self):
        self.write("recorder", {"counts": dict(self.counts)})

    def range(self, msg):
        return {"stamp": stamp(msg), "range": msg.range}

    def attitude(self, msg):
        return {
            "stamp": stamp(msg),
            "mask": msg.type_mask,
            "q": quat(msg.orientation),
            "rate": vec(msg.body_rate),
            "thrust": msg.thrust,
        }

    def rc_out(self, msg):
        channels = list(msg.channels)
        if any(channels[:4]):
            self.flying_until = time.monotonic() + FLYING_HOLD_S
        if self.due("motors"):
            self.write("motors", {"channels": channels})

    def battery(self, msg):
        self.write("battery", {"voltage": msg.voltage, "current": msg.current, "percent": msg.percentage})

    def state(self, msg):
        if msg.armed != self.armed:
            self.armed = msg.armed
            self.file.flush()
        self.write("state", {
            "armed": msg.armed,
            "mode": msg.mode,
            "status": msg.system_status,
            "manual": msg.manual_input,
        })

    def text(self, msg):
        self.write("text", {"severity": msg.severity, "text": msg.text})

    def sys(self, msg):
        self.write("sys", {
            "voltage_mv": msg.voltage_battery,
            "current_ca": msg.current_battery,
            "remaining": msg.battery_remaining,
        })


def main():
    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin(node)
    finally:
        node.file.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
