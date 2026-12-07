#!/usr/bin/env python3
"""Live OpenCV view of the drone camera, and the flight target picker.

Frames come from the drone rosbridge at ws://127.0.0.1:9001, topic
/<robot>/camera_node/image/compressed. YOLOE names the objects in DV_OBJECTS
(open vocabulary: typing a new name in the page adds it). The object typed in
the page is the flight target: its box is published on /drone_vision/yolo_detection
for the flight script. HSV thresholds still measure the color inside each box,
and a yellow duck the detector misses is named from its beak.

Settings (environment variables), with the birdie defaults:
  DV_ROBOT=birdie               robot name in the topic names
  DV_BRIDGE=ws://127.0.0.1:9001 rosbridge
  DV_BRIDGE_HOST=               host name for a virtual robot's gateway (<robot>.local); empty for birdie
  DV_HEIGHT_TOPIC=/<robot>/altitude_node/altitude
  DV_OBJECTS="rubber duck,doll" what the detector looks for at start
  DV_TARGET="rubber duck"       flight target at start
  DV_STOP_H="rubber duck:64"    box height in px that means "close" (stop and land), per object
  DV_STOP_H_DEFAULT=64          the same for any other object
  DV_MAX_FRAME_AGE_MS=400       drop older frames; 0 keeps every frame (sim, or a laptop clock that is off)
  DV_DETECT_HZ=0                most detector runs a second; 0 is as fast as it goes. In the sim the
                                detector shares the CPU with the simulator and PX4, so cap it there.
"""

import base64
import fcntl
import json
import math
import os
import socket
import struct
import termios
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs

import cv2
import numpy as np
import torch
from ultralytics import YOLOE
from websocket import WebSocketTimeoutException, create_connection

def _env_list(name, default):
    return [" ".join(part.strip().lower().split()) for part in os.environ.get(name, default).split(",") if part.strip()]


HOST = os.environ.get("DV_HOST", "127.0.0.1")
PORT = int(os.environ.get("DV_PORT", "8091"))
ROBOT = os.environ.get("DV_ROBOT", "birdie")
BRIDGE = os.environ.get("DV_BRIDGE", "ws://127.0.0.1:9001")
# A virtual robot's port 9001 is a gateway that routes by host name (<robot>.local).
# Empty (the real drone, through the SSH tunnel) sends the plain host.
BRIDGE_HOST = os.environ.get("DV_BRIDGE_HOST", "")


def bridge_connect():
    """Open a rosbridge websocket, with the gateway's host name when one is set."""
    options = {"timeout": 8}
    if BRIDGE_HOST:
        options["host"] = BRIDGE_HOST
    return create_connection(BRIDGE, **options)


# Sim only: Fly to also asks the waiting mission script to arm and fly. The request goes out
# as "fly" on /drone_vision/flight_request for a couple of seconds (rosbridge service calls
# get no answer through the virtual robot's gateway, so the script arms itself).
ARM_ON_FLY = os.environ.get("DV_ARM_ON_FLY", "0") == "1"
fly_until = 0.0


def arm_for_flight():
    """Ask the mission to arm when the drone is disarmed on the ground. Returns a short note."""
    global fly_until
    with state_lock:
        armed, height = flight_state.get("armed"), flight_state.get("height")
        stamp = flight_state["seen"].get("state")
    if stamp is None or time.time() - stamp > 3.0:
        return "no fly request: no flight controller state"
    if armed:
        return "no fly request: already armed"
    if height is not None and height > 0.1:
        return f"no fly request: height {height:.2f} m, not on the ground"
    fly_until = time.time() + 2.0
    return "fly request sent"
TOPIC = f"/{ROBOT}/camera_node/image/compressed"
HEIGHT_TOPIC = os.environ.get("DV_HEIGHT_TOPIC", f"/{ROBOT}/altitude_node/altitude")
# A frame older than this is dropped. The age is the laptop clock minus the
# drone's stamp, so a laptop clock that runs fast makes every frame look old.
MAX_FRAME_AGE_MS = float(os.environ.get("DV_MAX_FRAME_AGE_MS", "400"))
DETECT_HZ = float(os.environ.get("DV_DETECT_HZ", "0"))
ROOT = Path(__file__).resolve().parent
MODEL_PATH = ROOT / "yoloe-11s-seg.pt"
OPEN_NAMES = _env_list("DV_OBJECTS", "rubber duck,doll")
OPEN_CONF = float(os.environ.get("DV_OPEN_CONF", "0.25"))  # YOLOE confidence threshold
# The flight target is what the page's box says; it starts as DV_TARGET.
FLIGHT_TARGET = (_env_list("DV_TARGET", "rubber duck") or ["rubber duck"])[0]
if FLIGHT_TARGET not in OPEN_NAMES:
    OPEN_NAMES.append(FLIGHT_TARGET)
# Bumped when a typed name is added, so the detector is prompted again.
open_names_version = 0
# A duck smaller than this is too far away for the lock to survive a flight.
DUCK_MIN_H = 48
# A duck this tall is at the stopping distance. The drone stops there, then
# lands. The rule used to be 260 px, a duck 8 cm from the lens. From 0.3 m up
# a duck on the floor is never nearer than about 0.25 m, so that never
# happened, and on 2026-12-03 the drone flew into the duck. That hop began its
# approach with the duck about 48 px tall, 0.6 m or more away. 64 px is three
# quarters of that distance. Confirm the number with the duck on a table.
DUCK_STOP_H = 64
# Stop heights for other objects. A bigger object reaches a given box height
# from farther away, so each object has its own number. The "too far" height
# is three quarters of it, as for the duck.
STOP_H = {"rubber duck": DUCK_STOP_H}
for _pair in _env_list("DV_STOP_H", ""):
    _name, _, _px = _pair.rpartition(":")
    if _name and _px.strip().isdigit():
        STOP_H[_name.strip()] = int(_px)
STOP_H_DEFAULT = int(os.environ.get("DV_STOP_H_DEFAULT", str(DUCK_STOP_H)))


def stop_h(name):
    """Box height in px at which this object is close: the drone stops and lands."""
    return STOP_H.get(name, STOP_H_DEFAULT)


def min_h(name):
    """Smaller than this, the object is too far for the lock to survive a flight."""
    return DUCK_MIN_H if name == "rubber duck" else int(round(0.75 * stop_h(name)))
# Keep the last good box briefly so one missed frame does not drop the target.
DUCK_HOLD_S = 0.8
PRIMARY_ALIASES = {
    "rubber duck": "rubber duck",
    "duck": "rubber duck",
    "duckie": "rubber duck",
    "yellow duck": "rubber duck",
    "doll": "doll",
}
# birdie.yaml says fov 160. An equidistant model at 160° along this frame smears
# the picture. 110° along the published height straightens the shelves and keeps
# the center sharp. balance 0 fills the frame, so the rectified vertical field
# is about 99°. The on-robot intrinsic file is for porsche911, not this lens.
FISHEYE_VFOV_DEG = 110.0
DETECT_CONF = 0.40
COCO_NAMES = (
    "person", "bicycle", "car", "motorcycle", "airplane", "bus",
    "train", "truck", "boat", "traffic light", "fire hydrant",
    "stop sign", "parking meter", "bench", "bird", "cat", "dog",
    "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe",
    "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
    "skis", "snowboard", "sports ball", "kite", "baseball bat",
    "baseball glove", "skateboard", "surfboard", "tennis racket",
    "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl",
    "banana", "apple", "sandwich", "orange", "broccoli", "carrot",
    "hot dog", "pizza", "donut", "cake", "chair", "couch",
    "potted plant", "bed", "dining table", "toilet", "tv", "laptop",
    "mouse", "remote", "keyboard", "cell phone", "microwave",
    "oven", "toaster", "sink", "refrigerator", "book", "clock",
    "vase", "scissors", "teddy bear", "hair drier", "toothbrush",
)
# OpenCV hue is 0-179. Red wraps around 0.
COLOR_RANGES = {
    "red": (((0, 150, 50), (8, 255, 255)), ((170, 150, 50), (179, 255, 255))),
    "orange": (((9, 150, 50), (20, 255, 255)),),
    "yellow": (((21, 160, 70), (35, 255, 255)),),
    "green": (((36, 140, 50), (85, 255, 255)),),
    "blue": (((96, 150, 40), (130, 255, 255)),),
    "purple": (((131, 140, 40), (165, 255, 255)),),
}
COLOR_BGR = {
    "red": (40, 40, 220),
    "orange": (0, 140, 255),
    "yellow": (0, 220, 220),
    "green": (80, 200, 80),
    "blue": (220, 120, 40),
    "purple": (180, 60, 160),
}
# Typical real height of a class, used to turn the box height into meters.
# Color-only boxes stay direction-only, because a color has no known size.
NOMINAL_HEIGHT_M = {
    "person": 1.70,
    "bicycle": 1.00,
    "car": 1.45,
    "motorcycle": 1.10,
    "bus": 3.00,
    "truck": 3.00,
    "bottle": 0.25,
    "cup": 0.10,
    "chair": 0.90,
    "couch": 0.85,
    "potted plant": 0.40,
    "bed": 0.60,
    "dining table": 0.75,
    "tv": 0.45,
    "laptop": 0.22,
    "mouse": 0.04,
    "remote": 0.15,
    "keyboard": 0.03,
    "cell phone": 0.15,
    "book": 0.24,
    "clock": 0.25,
    "vase": 0.25,
    "scissors": 0.15,
    "teddy bear": 0.30,
    "rubber duck": 0.08,
    "doll": 0.25,
    "toothbrush": 0.18,
    "backpack": 0.45,
    "handbag": 0.30,
    "suitcase": 0.55,
    "umbrella": 0.90,
}

CLAHE = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
undistort_maps = None
undistort_size = None
rect_fx = 333.0
rect_fy = 333.0
rect_cx = 240.0
rect_cy = 320.0

state_lock = threading.Lock()
flight_lock = threading.Lock()
flight_msg = None
flight_state = {
    "armed": None,
    "mode": None,
    "status": None,
    "voltage": None,
    "percent": None,
    "height": None,
    "seen": {},
}
DUCK_CLASS_ID = 32.0
latest_jpeg = None
latest_bgr = None
annotated_jpeg = None
camera_ok = False
model_ready = False
infer_fps = 0.0
camera_fps = 0.0
skipped_frames = 0
frame_id = 0
last_frame_at = 0.0
# rosbridge "cbor-raw" hands over the serialized ROS message untouched. The JSON
# path made rosbridge print every 36 KB frame as text first, which held the
# picture to about 12 frames a second, 370 ms late. "json" is the old path.
CAMERA_ENCODING = os.environ.get("CAMERA_ENCODING", "cbor-raw")
CAMERA_THROTTLE_MS = int(os.environ.get("CAMERA_THROTTLE_MS", "20"))
target_name = FLIGHT_TARGET


def current_target():
    """The flight target: the typed object, or DV_TARGET while the box is empty."""
    return target_name or FLIGHT_TARGET
detections = []
matched = False
scene_classes = []
duck_lock = None
class_names = sorted(set(COCO_NAMES) | set(COLOR_RANGES) | set(OPEN_NAMES) | set(PRIMARY_ALIASES))
open_model = None


def relative_position(u, v, box_w, box_h, name, img_w, img_h):
    """Position of a box relative to the rectified camera.

    The frame has already been undistorted, so angles use the pinhole
    intrinsics from that remap. +forward is out of the lens, +right is
    image-right, +up is image-up. Yaw is positive when the object is to
    the right. Meters use NOMINAL_HEIGHT_M. A box cut off by the frame
    still returns the direction, without a distance.
    """
    yaw = math.atan((u - rect_cx) / rect_fx)
    pitch = math.atan((rect_cy - v) / rect_fy)
    forward = math.cos(pitch) * math.cos(yaw)
    right = math.cos(pitch) * math.sin(yaw)
    up = math.sin(pitch)
    assumed = NOMINAL_HEIGHT_M.get(name)
    truncated = (
        u - box_w / 2.0 <= 2
        or v - box_h / 2.0 <= 2
        or u + box_w / 2.0 >= img_w - 2
        or v + box_h / 2.0 >= img_h - 2
    )
    distance = None
    if assumed and box_h > 1 and not truncated:
        distance = rect_fy * assumed / float(box_h)
    return {
        "frame": "camera",
        "yaw_deg": round(math.degrees(yaw), 1),
        "pitch_deg": round(math.degrees(pitch), 1),
        "direction": [round(forward, 3), round(right, 3), round(up, 3)],
        "forward_m": None if distance is None else round(forward * distance, 2),
        "right_m": None if distance is None else round(right * distance, 2),
        "up_m": None if distance is None else round(up * distance, 2),
        "distance_m": None if distance is None else round(distance, 2),
        "size_assumed_m": assumed,
        "truncated": truncated,
    }


def ensure_undistort(width, height):
    """Build the fisheye remap once for this frame size."""
    global undistort_maps, undistort_size, rect_fx, rect_fy, rect_cx, rect_cy
    if undistort_maps is not None and undistort_size == (width, height):
        return
    focal = (height / 2.0) / math.radians(FISHEYE_VFOV_DEG / 2.0)
    camera = np.array(
        [[focal, 0.0, width / 2.0], [0.0, focal, height / 2.0], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    distortion = np.zeros((4, 1), dtype=np.float64)
    new_camera = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
        camera, distortion, (width, height), np.eye(3), balance=0.0,
    )
    undistort_maps = cv2.fisheye.initUndistortRectifyMap(
        camera, distortion, np.eye(3), new_camera, (width, height), cv2.CV_16SC2,
    )
    undistort_size = (width, height)
    rect_fx = float(new_camera[0, 0])
    rect_fy = float(new_camera[1, 1])
    rect_cx = float(new_camera[0, 2])
    rect_cy = float(new_camera[1, 2])
    vfov = math.degrees(2.0 * math.atan(height / (2.0 * rect_fy)))
    print(f"undistort {width}x{height} vertical {vfov:.0f} deg", flush=True)


def enhance(image):
    """Lift contrast and sharpen. Both stay inside a few milliseconds."""
    lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB)
    lightness, a_channel, b_channel = cv2.split(lab)
    lightness = CLAHE.apply(lightness)
    sharpened = cv2.cvtColor(cv2.merge((lightness, a_channel, b_channel)), cv2.COLOR_LAB2BGR)
    blurred = cv2.GaussianBlur(sharpened, (0, 0), 0.8)
    cv2.addWeighted(sharpened, 1.3, blurred, -0.3, 0, sharpened)
    return sharpened


def prepare_frame(frame):
    ensure_undistort(frame.shape[1], frame.shape[0])
    straightened = cv2.remap(frame, undistort_maps[0], undistort_maps[1], cv2.INTER_LINEAR)
    return enhance(straightened)


def paint_detections(frame, found, wanted):
    height, width = frame.shape[:2]
    cx0, cy0 = width // 2, height // 2
    cv2.drawMarker(frame, (cx0, cy0), (180, 180, 180), cv2.MARKER_CROSS, 24, 1)
    for item in found:
        x1, y1 = item["x"], item["y"]
        x2 = x1 + item["width"]
        y2 = y1 + item["height"]
        is_hit = item_hit(item, wanted)
        if is_hit:
            color = (80, 220, 80)
        elif item["kind"] == "color":
            color = COLOR_BGR[item["name"]]
        elif item.get("klass"):
            color = COLOR_BGR[item["klass"]]
        else:
            color = (240, 240, 240)
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
        label = f"{item['name']} {item['conf']:.2f}"
        if item.get("range") and item["range"] != "not seen":
            label = f"{label}  {item['range']}"
        if item.get("klass"):
            label = f"{label}  {item['klass']} {item['klass_conf']:.2f}"
        draw_label(frame, label, (x1 + 2, min(y2 - 4, y1 + 16)), color)
        if is_hit:
            cv2.line(frame, (cx0, cy0), (x1 + item["width"] // 2, y1 + item["height"] // 2), color, 2)
            rel = item["relative"]
            if rel["distance_m"] is not None:
                pos_text = f"F {rel['forward_m']:.1f}m  R {rel['right_m']:.1f}m"
            else:
                pos_text = f"yaw {rel['yaw_deg']:.0f} deg"
            draw_label(frame, pos_text, (x1, min(height - 8, y2 + 22)), color)


def decode_image_data(data):
    if isinstance(data, str):
        return base64.b64decode(data)
    if isinstance(data, list):
        return bytes(data)
    return bytes(data)


def pending_bytes(ws):
    sock = getattr(ws, "sock", None)
    if sock is None:
        return 0
    try:
        buf = bytearray(4)
        fcntl.ioctl(sock.fileno(), termios.FIONREAD, buf)
        return int.from_bytes(buf, "little")
    except OSError:
        return 0


def cbor_item(buf, pos=0):
    """Decode one CBOR item at pos. Returns (value, next position).

    Covers what a rosbridge cbor-raw publish holds: maps, arrays, text, byte
    strings, integers, floats, and tags.
    """
    first = buf[pos]
    major, info = first >> 5, first & 31
    pos += 1
    if major == 7:
        if info == 27:
            return struct.unpack_from(">d", buf, pos)[0], pos + 8
        if info == 26:
            return struct.unpack_from(">f", buf, pos)[0], pos + 4
        if info == 25:
            return struct.unpack_from(">e", buf, pos)[0], pos + 2
        return {20: False, 21: True}.get(info), pos
    if info < 24:
        value = info
    elif info == 24:
        value, pos = buf[pos], pos + 1
    elif info == 25:
        value, pos = struct.unpack_from(">H", buf, pos)[0], pos + 2
    elif info == 26:
        value, pos = struct.unpack_from(">I", buf, pos)[0], pos + 4
    elif info == 27:
        value, pos = struct.unpack_from(">Q", buf, pos)[0], pos + 8
    else:
        raise ValueError("unsupported CBOR length")
    if major == 0:
        return value, pos
    if major == 1:
        return -1 - value, pos
    if major == 2:
        return bytes(buf[pos:pos + value]), pos + value
    if major == 3:
        return bytes(buf[pos:pos + value]).decode("utf-8", "replace"), pos + value
    if major == 4:
        items = []
        for _ in range(value):
            item, pos = cbor_item(buf, pos)
            items.append(item)
        return items, pos
    if major == 5:
        pairs = {}
        for _ in range(value):
            key, pos = cbor_item(buf, pos)
            pairs[key], pos = cbor_item(buf, pos)
        return pairs, pos
    return cbor_item(buf, pos)  # major 6: a tag, keep the tagged value


def cdr_compressed_image(cdr):
    """(stamp in seconds, JPEG bytes) from a serialized sensor_msgs/CompressedImage."""
    order = "<" if cdr[1] == 1 else ">"
    pos = 4  # encapsulation header; alignment counts from here
    sec, nanosec = struct.unpack_from(order + "iI", cdr, pos)
    pos += 8
    for _ in range(2):  # frame_id, then format
        length = struct.unpack_from(order + "I", cdr, pos)[0]
        pos += 4 + length
        pos += -(pos - 4) % 4
    length = struct.unpack_from(order + "I", cdr, pos)[0]
    pos += 4
    if length <= 0 or pos + length > len(cdr):
        raise ValueError("bad image length")
    return sec + nanosec / 1e9, bytes(cdr[pos:pos + length])


def read_camera_message(raw):
    """(stamp in seconds or None, JPEG bytes) from one rosbridge message, or None.

    A binary frame is a cbor-raw publish. A text frame is the JSON form.
    """
    try:
        if isinstance(raw, (bytes, bytearray)):
            msg, _ = cbor_item(raw)
            if msg.get("op") != "publish":
                return None
            return cdr_compressed_image(msg["msg"]["bytes"])
        msg = json.loads(raw)
        if msg.get("op") != "publish":
            return None
        body = msg["msg"]
        stamp = body.get("header", {}).get("stamp", {})
        seconds = None
        if stamp.get("sec") is not None:
            seconds = stamp["sec"] + stamp.get("nanosec", 0) / 1e9
        return seconds, decode_image_data(body["data"])
    except (ValueError, KeyError, IndexError, TypeError, AttributeError, struct.error):
        return None


def frame_age_ms(frame):
    if frame is None or frame[0] is None:
        return None
    return (time.time() - frame[0]) * 1000.0


def latest_socket_message(ws):
    """Keep the newest camera message and drop a backlog.

    The subscription stays open and stale frames are discarded here. A frame
    older than 400 ms is not shown. The next read uses a short timeout so a
    half-arrived frame is not started. Returns (stamp, JPEG) or None.
    """
    global skipped_frames
    frame = read_camera_message(ws.recv())
    ws.settimeout(0.02)
    skipped = 0
    try:
        for _ in range(300):
            age = frame_age_ms(frame)
            stale = age is not None and 0 < MAX_FRAME_AGE_MS < age
            # One whole frame is about 38 KB, so less than that is a frame still arriving.
            if not stale and pending_bytes(ws) < 30000:
                break
            try:
                nxt = ws.recv()
            except (WebSocketTimeoutException, OSError):
                break
            if not nxt:
                break
            frame = read_camera_message(nxt)
            skipped += 1
    finally:
        ws.settimeout(8)
    skipped_frames += skipped
    return frame


def note_flight(key, **fields):
    with state_lock:
        flight_state.update(fields)
        flight_state["seen"][key] = time.time()


def flight_snapshot():
    """One line for the page: arm, mode, heartbeat, pack, and height."""
    now = time.time()
    with state_lock:
        data = {key: flight_state.get(key) for key in ("armed", "mode", "status", "voltage", "percent", "height")}
        seen = dict(flight_state["seen"])
        picture = now - last_frame_at <= 1.5

    def fresh(key, limit):
        stamp = seen.get(key)
        return stamp is not None and now - stamp <= limit

    armed = data["armed"] if fresh("state", 3.0) else None
    mode = data["mode"] if fresh("state", 3.0) else None
    status = data["status"] if fresh("state", 3.0) else None
    voltage = data["voltage"] if fresh("battery", 5.0) else None
    percent = data["percent"] if fresh("battery", 5.0) else None
    height = data["height"] if fresh("height", 2.0) else None
    # Without a live picture the drone cannot hold position or see the duck.
    ready = (armed is False and mode == "STABILIZED" and status == 3 and voltage is not None
             and height is not None and picture)
    if armed is False:
        arm_text = "DISARMED"
    elif armed is True:
        arm_text = "ARMED"
    else:
        arm_text = "arm --"
    if voltage is None:
        battery_text = "battery --"
    elif percent is None:
        battery_text = f"{voltage:.2f} V"
    else:
        battery_text = f"{voltage:.2f} V, {percent:.0f}%"
    line = "  ".join((
        arm_text,
        mode or "mode --",
        f"status {status}" if status is not None else "status --",
        battery_text,
        f"height {height:.2f} m" if height is not None else "height --",
    ))
    if not picture:
        line += "  NO CAMERA"
    return {
        "ready": ready,
        "line": line,
        "armed": armed,
        "mode": mode,
        "status": status,
        "voltage": None if voltage is None else round(voltage, 2),
        "percent": None if percent is None else round(percent),
        "height": None if height is None else round(height, 2),
    }


def paint_flight(view):
    info = flight_snapshot()
    width = view.shape[1]
    cv2.rectangle(view, (0, 0), (width, 58), (16, 16, 16), -1)
    if info["status"] == 8:
        color = (40, 40, 220)
    elif info["ready"]:
        color = (120, 210, 140)
    elif info["armed"]:
        color = (40, 170, 255)
    else:
        color = (180, 180, 180)
    parts = info["line"].split("  ")
    line1 = "  ".join(parts[:3])
    line2 = "  ".join(parts[3:])
    if info["ready"]:
        line1 = "READY  " + line1
    cv2.putText(view, line1, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
    cv2.putText(view, line2, (8, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
    return info


def flight_status_loop():
    """Second rosbridge connection. The camera socket stays on the image only."""
    topics = ("/mavros/state", "/mavros/battery", HEIGHT_TOPIC)
    while True:
        ws = None
        try:
            ws = bridge_connect()
            ws.settimeout(8)
            for topic in topics:
                ws.send(json.dumps({
                    "op": "subscribe",
                    "topic": topic,
                    "queue_length": 1,
                    "throttle_rate": 200,
                }))
            print("flight status subscribed", flush=True)
            while True:
                raw = ws.recv()
                if isinstance(raw, bytes):
                    raw = raw.decode("utf-8", "replace")
                msg = json.loads(raw)
                if msg.get("op") != "publish":
                    continue
                topic = msg.get("topic")
                body = msg.get("msg") or {}
                if topic == "/mavros/state":
                    note_flight(
                        "state",
                        armed=bool(body.get("armed")),
                        mode=body.get("mode") or None,
                        status=body.get("system_status"),
                    )
                elif topic == "/mavros/battery":
                    voltage = body.get("voltage")
                    percent = body.get("percentage")
                    if not isinstance(voltage, (int, float)) or voltage <= 0:
                        continue
                    shown = None
                    if isinstance(percent, (int, float)) and percent >= 0:
                        shown = percent * 100.0 if percent <= 1 else percent
                    note_flight("battery", voltage=float(voltage), percent=shown)
                elif topic == HEIGHT_TOPIC:
                    height = body.get("range")
                    if isinstance(height, (int, float)) and height >= 0:
                        note_flight("height", height=float(height))
        except Exception as exc:
            print("flight status reconnect:", exc, flush=True)
            time.sleep(1)
        finally:
            if ws is not None:
                try:
                    ws.close()
                except Exception:
                    pass


def camera_loop():
    global latest_jpeg, latest_bgr, annotated_jpeg, camera_ok, camera_fps, frame_id, last_frame_at
    global skipped_frames
    while True:
        ws = None
        try:
            ws = bridge_connect()
            ws.settimeout(8)
            try:
                ws.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                pass
            request = {
                "op": "subscribe",
                "topic": TOPIC,
                "queue_length": 1,
                "throttle_rate": CAMERA_THROTTLE_MS,
            }
            if CAMERA_ENCODING != "json":
                request["compression"] = CAMERA_ENCODING
            ws.send(json.dumps(request))
            print(f"camera subscribed, {CAMERA_ENCODING}, every {CAMERA_THROTTLE_MS} ms", flush=True)
            window_start = time.time()
            window_count = 0
            while True:
                try:
                    frame = latest_socket_message(ws)
                except WebSocketTimeoutException:
                    with state_lock:
                        camera_ok = False
                    print("camera idle, keeping the subscription", flush=True)
                    continue
                if frame is None:
                    continue
                jpg = frame[1]
                age_ms = frame_age_ms(frame)
                if age_ms is not None and 0 < MAX_FRAME_AGE_MS < age_ms:
                    continue
                decoded = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
                if decoded is None:
                    continue
                started = time.perf_counter()
                clean = prepare_frame(decoded)
                track_duck(clean)
                target = current_target()
                with state_lock:
                    duck = next((item for item in detections if item["name"] == target), None)
                    duck = dict(duck) if duck else None
                note_flight_target(duck, clean.shape[1], clean.shape[0])
                with state_lock:
                    latest_bgr = clean
                    latest_jpeg = jpg
                    overlay = list(detections)
                    wanted = target_name
                view = clean.copy()
                paint_detections(view, overlay, wanted)
                paint_flight(view)
                ok, buf = cv2.imencode(".jpg", view, [int(cv2.IMWRITE_JPEG_QUALITY), 72])
                prepare_ms = (time.perf_counter() - started) * 1000.0
                window_count += 1
                now = time.time()
                fps = None
                if now - window_start >= 1:
                    fps = window_count / (now - window_start)
                    window_count = 0
                    window_start = now
                    age = f", frame age {age_ms:.0f} ms" if age_ms is not None else ""
                    dropped, skipped_frames = skipped_frames, 0
                    print(f"camera {fps:.0f} fps, prepare {prepare_ms:.1f} ms{age}, skipped {dropped}", flush=True)
                if not ok:
                    continue
                with state_lock:
                    annotated_jpeg = buf.tobytes()
                    frame_id += 1
                    last_frame_at = time.time()
                    camera_ok = True
                    if fps is not None:
                        camera_fps = fps
        except Exception as exc:
            with state_lock:
                camera_ok = False
            print("camera reconnect:", exc, flush=True)
            time.sleep(1)
        finally:
            if ws is not None:
                try:
                    ws.close()
                except Exception:
                    pass


def current_frame():
    """The newest annotated frame. A frozen picture is marked, so it is not read as live."""
    with state_lock:
        jpg = annotated_jpeg
        age = time.time() - last_frame_at
    if not jpg:
        return blank_frame("waiting for camera")
    if age <= 2.0:
        return jpg
    view = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
    if view is None:
        return jpg
    mark_stopped(view, age)
    ok, buf = cv2.imencode(".jpg", view, [int(cv2.IMWRITE_JPEG_QUALITY), 72])
    return buf.tobytes() if ok else jpg


def mark_stopped(view, age):
    """Dim a frozen picture and write the notice across its middle.

    The Mission Control camera block crops the top and bottom of this tall
    picture, so a notice at the top edge is cut off there.
    """
    height, width = view.shape[:2]
    view[:] = (view * 0.35).astype(np.uint8)
    middle = height // 2
    cv2.rectangle(view, (0, middle - 46), (width, middle + 46), (30, 30, 190), -1)
    lines = (
        ("CAMERA STOPPED", 1.0, 2, middle - 8),
        (f"no picture for {age:.0f} s. Do not arm.", 0.6, 1, middle + 28),
    )
    for text, scale, thick, baseline in lines:
        size = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, thick)[0]
        left = max(4, (width - size[0]) // 2)
        cv2.putText(view, text, (left, baseline), cv2.FONT_HERSHEY_SIMPLEX, scale, (255, 255, 255), thick,
                    cv2.LINE_AA)


def blank_frame(text):
    image = np.zeros((640, 480, 3), dtype=np.uint8)
    cv2.putText(image, text, (24, 320), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (220, 220, 220), 2)
    ok, buf = cv2.imencode(".jpg", image)
    return buf.tobytes() if ok else b""


def yolox_anchors():
    """Grid priors for the 640 input. Shape (8400, 2) and (8400, 1)."""
    grids = []
    expanded = []
    for stride in (8, 16, 32):
        size = 640 // stride
        xv, yv = np.meshgrid(np.arange(size), np.arange(size))
        grid = np.stack((xv, yv), 2).reshape(-1, 2)
        grids.append(grid)
        expanded.append(np.full((grid.shape[0], 1), stride, dtype=np.float32))
    return np.concatenate(grids), np.concatenate(expanded)


def detect_objects(frame):
    """Rubber duck and doll boxes from the open-vocabulary model."""
    result = open_model.predict(frame, conf=OPEN_CONF, verbose=False, imgsz=640)[0]
    found = []
    if result.boxes is None or len(result.boxes) == 0:
        return found
    height, width = frame.shape[:2]
    for box, score, class_id in zip(result.boxes.xyxy, result.boxes.conf, result.boxes.cls):
        x1, y1, x2, y2 = [int(round(float(value))) for value in box.tolist()]
        x1 = max(0, min(width - 1, x1))
        y1 = max(0, min(height - 1, y1))
        x2 = max(x1 + 1, min(width, x2))
        y2 = max(y1 + 1, min(height, y2))
        if x2 - x1 < 8 or y2 - y1 < 8:
            continue
        found.append({
            "name": result.names[int(class_id)],
            "conf": round(float(score), 2),
            "x": x1,
            "y": y1,
            "w": x2 - x1,
            "h": y2 - y1,
        })
    found.sort(key=lambda item: item["conf"], reverse=True)
    return found[:8]


def looks_like_duck(frame, item):
    """A yellow region with an orange beak is the rubber duck.

    The top-down duck scores too low for the detector. The beak is the
    part a plain yellow box or the yellow drone carton does not have.
    """
    if item["name"] != "yellow":
        return False
    area = item["w"] * item["h"]
    if area > 0.2 * frame.shape[0] * frame.shape[1]:
        return False
    crop = frame[item["y"]:item["y"] + item["h"], item["x"]:item["x"] + item["w"]]
    if crop.size == 0:
        return False
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    orange = cv2.inRange(hsv, np.array((5, 100, 70)), np.array((22, 255, 255)))
    return float(cv2.countNonZero(orange)) / float(area) >= 0.015


def duck_flight_range(record):
    """Whether a locked duck is big enough, still inside the picture, or close.

    Too far and the beak drops out between frames. Touching the border means
    the next move will lose it. Close is the stopping distance: the drone
    stops and lands. A duck cut off by the border counts as close when the
    part that shows is already that tall.
    """
    if record is None:
        return "not seen"
    if record["height"] >= stop_h(record["name"]):
        return "close"
    if record["relative"].get("truncated"):
        return "at the edge"
    if record["height"] < min_h(record["name"]):
        return "too far"
    return "in range"


def follow_duck(frame, hint):
    """Yellow duck body nearest the last box.

    Once a duck is locked, the search stays around that box and the body may
    grow as the drone gets closer. A new lock still has to show an orange beak
    and stay under a fifth of the frame, so the yellow carton is not the duck.
    """
    if hint is None:
        return None
    height, width = frame.shape[:2]
    x, y, box_w, box_h = hint
    pad = int(max(box_w, box_h) * 0.85)
    x0 = max(0, x - pad)
    y0 = max(0, y - pad)
    x1 = min(width, x + box_w + pad)
    y1 = min(height, y + box_h + pad)
    crop = frame[y0:y1, x0:x1]
    if crop.size == 0:
        return None
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array((18, 120, 60)), np.array((42, 255, 255)))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    count, _, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
    cx = x + box_w / 2.0 - x0
    cy = y + box_h / 2.0 - y0
    best = None
    best_dist = 1e9
    for index in range(1, count):
        sx, sy, sw, sh, area = [int(v) for v in stats[index]]
        if area < 200 or sw < 10 or sh < 10:
            continue
        if sw * sh > 0.45 * width * height:
            continue
        dist = (sx + sw / 2.0 - cx) ** 2 + (sy + sh / 2.0 - cy) ** 2
        if dist < best_dist:
            best_dist = dist
            best = (sx, sy, sw, sh)
    if best is None or best_dist > (max(box_w, box_h) * 1.25) ** 2:
        return None
    sx, sy, sw, sh = best
    found = {"name": "yellow", "x": sx + x0, "y": sy + y0, "w": sw, "h": sh}
    if looks_like_duck(frame, found):
        return (found["x"], found["y"], found["w"], found["h"])
    previous = (x, y, box_w, box_h)
    current = (found["x"], found["y"], found["w"], found["h"])
    if box_iou(current, previous) > 0.2 and found["w"] * found["h"] < 0.35 * width * height:
        return current
    return None


def remember_duck(box, conf, name="rubber duck"):
    """Lock onto the flight target's box. The name says which object the lock is on."""
    global duck_lock
    with state_lock:
        duck_lock = {"box": tuple(int(v) for v in box), "conf": conf, "t": time.time(), "name": name}


def follow_target(frame, hint):
    """New box for the locked target between detector frames, or None to hold the last one.

    Only the rubber duck has a color follower (its yellow body). Any other
    target holds its last box for DUCK_HOLD_S until the detector sees it again.
    """
    if hint.get("name", "rubber duck") != "rubber duck":
        return None
    return follow_duck(frame, hint["box"])


def duck_from_lock(frame, objects, colors, target=None):
    """Fresh detection of the flight target, or the lock following the last box."""
    global duck_lock
    target = target or current_target()
    fresh = next((item for item in objects if item["name"] == target), None)
    if fresh is None and target == "rubber duck":
        for item in colors:
            if looks_like_duck(frame, item):
                fresh = dict(item)
                fresh["name"] = "rubber duck"
                break
    now = time.time()
    if fresh is not None:
        remember_duck((fresh["x"], fresh["y"], fresh["w"], fresh["h"]), fresh["conf"], target)
        return fresh, False
    with state_lock:
        hint = None if duck_lock is None else dict(duck_lock)
    stale = hint is not None and (now - hint["t"] > DUCK_HOLD_S or hint.get("name") != target)
    if hint is None or stale:
        with state_lock:
            if duck_lock is not None and (now - duck_lock["t"] > DUCK_HOLD_S or duck_lock.get("name") != target):
                duck_lock = None
        return None, False
    followed = follow_target(frame, hint)
    if followed is not None:
        remember_duck(followed, hint["conf"], target)
        return {
            "name": target,
            "conf": hint["conf"],
            "x": followed[0],
            "y": followed[1],
            "w": followed[2],
            "h": followed[3],
        }, False
    x, y, box_w, box_h = hint["box"]
    return {
        "name": target,
        "conf": hint["conf"],
        "x": x,
        "y": y,
        "w": box_w,
        "h": box_h,
    }, True


def color_boxes(frame):
    """Saturated color regions.

    Confidence is the mean saturation of the matching pixels, from 0 to 1.
    The saturation floor drops dim table reflections, which take on a hue
    without actually being that color.
    """
    height, width = frame.shape[:2]
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    min_area = max(600, int(0.002 * width * height))
    found = []
    for name, spans in COLOR_RANGES.items():
        mask = None
        for low, high in spans:
            part = cv2.inRange(hsv, np.array(low), np.array(high))
            mask = part if mask is None else cv2.bitwise_or(mask, part)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
        for index in range(1, count):
            x, y, box_w, box_h, area = [int(v) for v in stats[index]]
            if area < min_area or box_w < 12 or box_h < 12:
                continue
            if box_w * box_h > 0.6 * width * height:
                continue
            if area / float(box_w * box_h) < 0.25:
                continue
            pixels = hsv[labels == index]
            confidence = float(pixels[:, 1].mean()) / 255.0
            if confidence < 0.55:
                continue
            found.append({
                "name": name,
                "conf": round(confidence, 2),
                "area": area,
                "x": x,
                "y": y,
                "w": box_w,
                "h": box_h,
            })
    found.sort(key=lambda item: (item["conf"], item["area"]), reverse=True)
    kept = []
    for item in found:
        box = (item["x"], item["y"], item["w"], item["h"])
        if any(box_iou(box, (other["x"], other["y"], other["w"], other["h"])) > 0.5 for other in kept):
            continue
        kept.append(item)
        if len(kept) == 6:
            break
    return kept


def color_inside(frame, x, y, w, h):
    """Strongest saturated color inside an object box.

    The color uses that box, so the label sits on the same rectangle as
    the classification. Skin and glare stay out because the saturation
    floor is the same one used for color boxes.
    """
    if w < 8 or h < 8:
        return None
    hsv = cv2.cvtColor(frame[y:y + h, x:x + w], cv2.COLOR_BGR2HSV)
    area = float(w * h)
    best = None
    for name, spans in COLOR_RANGES.items():
        mask = None
        for low, high in spans:
            part = cv2.inRange(hsv, np.array(low), np.array(high))
            mask = part if mask is None else cv2.bitwise_or(mask, part)
        count = int(cv2.countNonZero(mask))
        if count < 0.05 * area:
            continue
        saturation = float(hsv[..., 1][mask > 0].mean()) / 255.0
        if best is None or saturation > best[0]:
            best = (saturation, name, round(saturation, 2))
    if best is None:
        return None
    return best[1], best[2]


def overlaps_object(color, objects):
    cx = color["x"] + color["w"] / 2.0
    cy = color["y"] + color["h"] / 2.0
    for obj in objects:
        if obj["x"] <= cx <= obj["x"] + obj["w"] and obj["y"] <= cy <= obj["y"] + obj["h"]:
            return True
        if box_iou(
            (color["x"], color["y"], color["w"], color["h"]),
            (obj["x"], obj["y"], obj["w"], obj["h"]),
        ) > 0.15:
            return True
    return False


def box_iou(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    ix1, iy1 = max(ax, bx), max(ay, by)
    ix2, iy2 = min(ax + aw, bx + bw), min(ay + ah, by + bh)
    inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
    union = aw * ah + bw * bh - inter
    if union <= 0:
        return 0.0
    return inter / float(union)


def draw_label(image, text, origin, color):
    cv2.putText(image, text, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3)
    cv2.putText(image, text, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1)


def canonical_target(name):
    """Map a typed name onto a detector class. Empty goes back to DV_TARGET.

    YOLOE is open vocabulary: a name it is not prompted with yet is added to
    its prompt list, so any object can be typed. A color name stays a color.
    """
    global open_names_version
    key = " ".join(name.strip().lower().split())
    if not key:
        return ""
    if len(key) > 40 or not all(ch.isalnum() or ch in " -'" for ch in key):
        return None
    key = PRIMARY_ALIASES.get(key, key)
    if key in COLOR_RANGES:
        return key
    with state_lock:
        if key not in OPEN_NAMES:
            OPEN_NAMES.append(key)
            open_names_version += 1
    return key


def item_hit(item, wanted):
    name = item["name"].lower()
    if not wanted:
        return name == current_target()
    if name == wanted or wanted in name:
        return True
    klass = (item.get("klass") or "").lower()
    return klass == wanted


def detection_record(item, kind, width, height):
    x, y, box_w, box_h = item["x"], item["y"], item["w"], item["h"]
    rel = relative_position(
        x + box_w / 2.0, y + box_h / 2.0, box_w, box_h, item["name"], width, height,
    )
    return {
        "name": item["name"],
        "conf": item["conf"],
        "kind": kind,
        "klass": None,
        "klass_conf": None,
        "x": x,
        "y": y,
        "dx": int(x + box_w / 2.0 - width / 2.0),
        "dy": int(y + box_h / 2.0 - height / 2.0),
        "width": box_w,
        "height": box_h,
        "relative": rel,
    }


def track_duck(frame):
    """Move the locked duck with the camera, between detector frames.

    The detector runs at about 2 fps. The camera runs at about 8. Following
    the yellow body on every camera frame keeps the box on the duck so a
    flight does not see the target vanish between detector updates.
    """
    global duck_lock
    hint = None
    with state_lock:
        if duck_lock is not None:
            hint = dict(duck_lock)
    if hint is None:
        return
    name = hint.get("name", "rubber duck")
    if name != current_target():
        return  # the target changed; the detector thread drops the old lock
    followed = follow_target(frame, hint)
    height, width = frame.shape[:2]
    now = time.time()
    if followed is None and now - hint["t"] > DUCK_HOLD_S:
        with state_lock:
            if duck_lock is not None and now - duck_lock["t"] > DUCK_HOLD_S:
                duck_lock = None
                detections[:] = [item for item in detections if item["name"] != name]
        return
    held = followed is None
    box = hint["box"] if held else followed
    if not held:
        remember_duck(box, hint["conf"], name)
    record = detection_record(
        {"name": name, "conf": hint["conf"], "x": box[0], "y": box[1], "w": box[2], "h": box[3]},
        "class", width, height,
    )
    record["primary"] = True
    record["held"] = held
    record["range"] = duck_flight_range(record)
    with state_lock:
        others = [item for item in detections if item["name"] != name]
        detections[:] = [record, *others]


def note_flight_target(record, width, height):
    """Hand the rubber-duck lock to the flight script on the drone.

    The wire layout matches the simulator detector: class, confidence,
    center, image error, and normalized box size. The last value says where
    the duck sits: 1 in range, 2 too far, 3 close (stop and land), 4 touching
    the edge.
    """
    global flight_msg
    if record is None or width < 2 or height < 2:
        payload = None
    else:
        cx = record["x"] + record["width"] / 2.0
        cy = record["y"] + record["height"] / 2.0
        range_code = {
            "in range": 1.0,
            "too far": 2.0,
            "close": 3.0,
            "at the edge": 4.0,
        }.get(record.get("range"), 0.0)
        payload = [
            DUCK_CLASS_ID,
            float(record["conf"]),
            cx / width,
            cy / height,
            (cx - (width - 1) / 2.0) / ((width - 1) / 2.0),
            (cy - (height - 1) / 2.0) / ((height - 1) / 2.0),
            record["width"] / width,
            record["height"] / height,
            range_code,
        ]
    with flight_lock:
        flight_msg = payload


def flight_publish_loop():
    """Publish the duck lock to birdie. The flight script runs on the Pi."""
    while True:
        ws = None
        try:
            ws = bridge_connect()
            ws.settimeout(8)
            ws.send(json.dumps({
                "op": "advertise",
                "topic": "/drone_vision/yolo_detection",
                "type": "std_msgs/msg/Float32MultiArray",
            }))
            if ARM_ON_FLY:
                ws.send(json.dumps({"op": "advertise", "topic": "/drone_vision/flight_request",
                                    "type": "std_msgs/msg/String"}))
            print("flight link up", flush=True)
            while True:
                with flight_lock:
                    payload = None if flight_msg is None else list(flight_msg)
                if payload is not None:
                    ws.send(json.dumps({
                        "op": "publish",
                        "topic": "/drone_vision/yolo_detection",
                        "msg": {"data": payload},
                    }))
                if ARM_ON_FLY and time.time() < fly_until:
                    ws.send(json.dumps({"op": "publish", "topic": "/drone_vision/flight_request",
                                        "msg": {"data": "fly"}}))
                time.sleep(0.1)
        except Exception as exc:
            print("flight link reconnect:", exc, flush=True)
            time.sleep(1)
        finally:
            if ws is not None:
                try:
                    ws.close()
                except Exception:
                    pass


def infer_loop():
    global annotated_jpeg, model_ready, infer_fps, detections, matched, scene_classes
    global open_model
    print("loading", MODEL_PATH.name, flush=True)
    cv2.setNumThreads(2)
    torch.set_num_threads(2)
    open_model = YOLOE(str(MODEL_PATH))
    with state_lock:
        names, prompted = list(OPEN_NAMES), open_names_version
    open_model.set_classes(names, open_model.get_text_pe(names))
    with state_lock:
        model_ready = True
    print("detector ready", ", ".join(names), flush=True)
    last_tick = time.time()
    last_run = 0.0
    frames = 0
    seen_frame = -1
    while True:
        with state_lock:
            if open_names_version != prompted:
                names, prompted = list(OPEN_NAMES), open_names_version
            else:
                names = None
        if names is not None:
            # A typed name the detector did not know yet: prompt it again with the full list.
            open_model.set_classes(names, open_model.get_text_pe(names))
            print("detector now looks for", ", ".join(names), flush=True)
        with state_lock:
            if latest_bgr is None or frame_id == seen_frame:
                frame = None
                wanted = ""
            else:
                frame = latest_bgr
                seen_frame = frame_id
                wanted = target_name.strip().lower()
        if frame is None:
            time.sleep(0.005)
            continue
        if DETECT_HZ > 0:
            wait = last_run + 1.0 / DETECT_HZ - time.time()
            if wait > 0:
                time.sleep(wait)
        last_run = time.time()
        height, width = frame.shape[:2]
        target = current_target()
        objects = detect_objects(frame)
        colors = color_boxes(frame)
        duck, held = duck_from_lock(frame, objects, colors, target)
        found = []
        if duck is not None:
            record = detection_record(duck, "class", width, height)
            inside = color_inside(frame, duck["x"], duck["y"], duck["w"], duck["h"])
            if inside is not None:
                record["klass"] = inside[0]
                record["klass_conf"] = inside[1]
            record["held"] = held
            record["range"] = duck_flight_range(record)
            found.append(record)
        tracked = list(objects)
        if duck is not None:
            tracked.append(duck)
        for item in objects:
            if item["name"] == target:
                continue
            record = detection_record(item, "class", width, height)
            inside = color_inside(frame, item["x"], item["y"], item["w"], item["h"])
            if inside is not None:
                record["klass"] = inside[0]
                record["klass_conf"] = inside[1]
            found.append(record)
        for item in colors:
            if looks_like_duck(frame, item) or overlaps_object(item, tracked):
                continue
            found.append(detection_record(item, "color", width, height))
        for record in found:
            record["primary"] = record["name"] == target
        found.sort(key=lambda record: (not record["primary"], record["kind"] != "class", -record["conf"]))
        scene = [{"name": item["name"], "conf": item["conf"]} for item in objects[:3]]

        frames += 1
        now = time.time()
        if now - last_tick >= 1:
            fps = frames / (now - last_tick)
            frames = 0
            last_tick = now
        else:
            fps = None
        with state_lock:
            detections = found
            scene_classes = scene
            matched = any(item_hit(item, wanted) for item in found)
            if fps is not None:
                infer_fps = fps


PAGE = """<!doctype html>
<html>
<head>
<meta charset="utf-8">
<title>drone vision</title>
<style>
  body { margin: 0; background: #121417; color: #e8e8e8; font: 16px/1.45 sans-serif; }
  header { padding: 16px 20px 0; }
  h1 { font-size: 20px; margin: 0 0 4px; }
  main { display: grid; grid-template-columns: minmax(0, 1fr) 320px; gap: 16px; padding: 16px 20px 24px; }
  img { max-width: 100%; max-height: calc(100vh - 150px); width: auto; height: auto; object-fit: contain; background: #000; display: block; margin: 0 auto; }
  form { display: flex; gap: 8px; }
  input, button { font: inherit; padding: 8px 10px; }
  input { flex: 1; }
  ul { padding-left: 18px; }
  .hit { color: #86e29b; }
  .armed { color: #ffb020; }
  .muted { color: #9aa0a6; }
  @media (max-width: 800px) {
    main { grid-template-columns: 1fr; }
  }
</style>
</head>
<body>
<header>
  <h1>drone vision</h1>
  <p class="muted">Type the object to fly to and press Fly to. That object is the flight target: once it is seen, the lock follows it and stays on while it remains fully in frame and large enough to fly toward. A name the detector does not know yet is added to what it looks for. An empty box goes back to the default target.</p>
</header>
<main>
  <img id="camera" alt="Annotated camera">
  <section>
    <p id="primaries" class="muted">Flight target.</p>
    <form id="find">
      <input id="target" name="target" placeholder="rubber duck, stop sign, ..." autocomplete="off">
      <button>Fly to</button>
    </form>
    <p id="flight" class="muted">Waiting for the flight controller.</p>
    <p id="summary" class="muted">Waiting for the camera.</p>
    <p id="position" class="hit"></p>
    <ul id="list"></ul>
  </section>
</main>
<script>
const camera = document.getElementById("camera");
async function showLatest() {
  while (true) {
    try {
      const response = await fetch("/frame.jpg", {cache: "no-store"});
      const blob = await response.blob();
      const url = URL.createObjectURL(blob);
      const previous = camera.dataset.url;
      camera.src = url;
      camera.dataset.url = url;
      if (previous) URL.revokeObjectURL(previous);
    } catch (err) {
      await new Promise((resolve) => setTimeout(resolve, 200));
    }
  }
}
showLatest();
const summary = document.getElementById("summary");
const flight = document.getElementById("flight");
const position = document.getElementById("position");
const primaries = document.getElementById("primaries");
const list = document.getElementById("list");
const input = document.getElementById("target");
let editing = false;  // typed but not sent yet: keep the refresh from overwriting it
input.addEventListener("input", () => { editing = true; });
function place(rel) {
  if (!rel) return "";
  const turn = `yaw ${rel.yaw_deg}°`;
  if (rel.distance_m == null) return rel.truncated ? `${turn}, box is cut off` : turn;
  return `${turn}, forward ${rel.forward_m} m, right ${rel.right_m} m, up ${rel.up_m} m`;
}
function line(item) {
  let text = `${item.name} ${item.conf}`;
  if (item.klass) text += ` / ${item.klass} ${item.klass_conf}`;
  const where = place(item.relative);
  if (where) text += `  ${where}`;
  else if (item.kind === "class") text += "  classification";
  return text;
}
document.getElementById("find").addEventListener("submit", async (event) => {
  event.preventDefault();
  const body = new URLSearchParams({target: input.value});
  const response = await fetch("/target", {method: "POST", body});
  const payload = await response.json();
  if (response.ok) editing = false;
  if (!response.ok) summary.textContent = `'${payload.target}' is not a name the detector can look for (letters, spaces and dashes only).`;
});
async function tick() {
  const status = await fetch("/status").then((r) => r.json());
  if (document.activeElement !== input && !editing) input.value = status.target;
  summary.textContent = status.summary;
  summary.className = status.matched ? "hit" : "muted";
  const craft = status.flight || {};
  flight.textContent = craft.line || "Waiting for the flight controller.";
  flight.className = craft.ready ? "hit" : (craft.armed ? "armed" : "muted");
  position.textContent = status.target_relative ? place(status.target_relative) : "";
  primaries.replaceChildren();
  for (const item of status.primaries || []) {
    const row = document.createElement("div");
    const where = item.seen ? place(item.relative) : "";
    row.textContent = item.seen
      ? `${item.name}  ${item.range || "in frame"}  ${item.conf.toFixed(2)}${where ? "  " + where : ""}`
      : `${item.name}  not in frame`;
    row.className = item.seen ? "hit" : "muted";
    primaries.appendChild(row);
  }
  list.replaceChildren();
  for (const item of status.detections) {
    const li = document.createElement("li");
    li.textContent = line(item);
    if (item.hit) li.className = "hit";
    list.appendChild(li);
  }
}
setInterval(tick, 400);
tick();
</script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def _send(self, code, body, content_type):
        data = body if isinstance(body, bytes) else body.encode()
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path.startswith("/status"):
            self._send(200, json.dumps(snapshot()), "application/json")
            return
        if self.path.startswith("/flight"):  # sim: scripts/sim_page_relay.py polls this
            with flight_lock:
                lock = None if flight_msg is None else list(flight_msg)
            self._send(200, json.dumps({"lock": lock, "fly": time.time() < fly_until}), "application/json")
            return
        if self.path.startswith("/frame.jpg"):
            self._send(200, current_frame(), "image/jpeg")
            return
        if self.path.startswith("/stream"):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            try:
                self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 32 * 1024)
            except OSError:
                pass
            try:
                while True:
                    jpg = current_frame()
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n")
                    self.wfile.write(jpg)
                    self.wfile.write(b"\r\n")
                    self.wfile.flush()
                    time.sleep(0.03)
            except (BrokenPipeError, ConnectionResetError):
                return
            return
        self._send(200, PAGE, "text/html; charset=utf-8")

    def do_POST(self):
        if self.path.startswith("/target"):
            length = int(self.headers.get("Content-Length", "0"))
            fields = parse_qs(self.rfile.read(length).decode())
            raw_name = fields.get("target", [""])[0]
            name = canonical_target(raw_name)
            global target_name, duck_lock
            if name is None:
                self._send(400, json.dumps({"error": "unknown class", "target": raw_name}), "application/json")
                return
            with state_lock:
                if (name or FLIGHT_TARGET) != current_target():
                    duck_lock = None  # a lock on the old target must not steer toward it
                target_name = name
            print(f"flight target: {current_target()}", flush=True)
            if ARM_ON_FLY:
                try:
                    note = arm_for_flight()
                except Exception as exc:
                    note = f"arming failed: {exc}"
                print(f"fly to: {note}", flush=True)
            self._send(200, json.dumps(snapshot()), "application/json")
            return
        self._send(404, "not found", "text/plain")


def snapshot():
    with state_lock:
        wanted = target_name
        dets = [dict(item) for item in detections]
        cam = camera_ok
        ready = model_ready
        fps = infer_fps
        cam_fps = camera_fps
        scene = list(scene_classes)
    for item in dets:
        item["hit"] = item_hit(item, wanted)
    hits = [item for item in dets if item["hit"]]
    located = [item for item in hits if item.get("relative")]
    target_relative = None
    if located:
        target_relative = max(located, key=lambda item: item.get("height", 0))["relative"]
    hit = bool(hits)
    flight_target = current_target()
    primaries = []
    for name in (flight_target,):
        seen = [item for item in dets if item["name"] == name]
        best = max(seen, key=lambda item: item["conf"]) if seen else None
        primaries.append({
            "name": name,
            "seen": best is not None,
            "range": "not seen" if best is None else best.get("range") or duck_flight_range(best),
            "conf": None if best is None else best["conf"],
            "relative": None if best is None else best.get("relative"),
        })
    if not wanted:
        hit = all(item["seen"] for item in primaries)
        target_relative = None
    if not cam:
        summary = f"Camera stream is down. The drone bridge ({BRIDGE}) has to stay open."
    elif not ready:
        summary = f"Camera is live at {cam_fps:.0f} fps. Loading the detector."
    elif not wanted or wanted == flight_target:
        duck = next((item for item in dets if item["name"] == flight_target), None)
        state = "not seen" if duck is None else duck.get("range") or duck_flight_range(duck)
        hit = state in ("in range", "close")
        label = flight_target[0].upper() + flight_target[1:]
        if state == "in range":
            summary = (
                f"{label} is in range at {duck['conf']:.2f}, "
                f"yaw {duck['relative']['yaw_deg']}°. The lock is holding."
            )
        elif state == "too far":
            summary = f"{label} is in frame, but it is too far away to keep the lock through a flight."
        elif state == "close":
            summary = (
                f"{label} is close: {duck['height']} px tall, and {stop_h(flight_target)} px is the stopping "
                "distance. In flight the drone stops here and lands."
            )
        elif state == "at the edge":
            summary = f"{label} is leaving the frame. Bring it back to the center before a flight."
        else:
            summary = f"Looking for the {flight_target}. It is not in the frame. Camera {cam_fps:.0f} fps."
    elif wanted and hit and target_relative and target_relative["distance_m"] is not None:
        summary = (
            f"Seeing {wanted}. Forward {target_relative['forward_m']} m, "
            f"right {target_relative['right_m']} m, up {target_relative['up_m']} m."
        )
    elif wanted and hit and target_relative:
        summary = f"Seeing {wanted}. Yaw {target_relative['yaw_deg']}°."
    elif wanted and hit:
        conf = hits[0]["conf"]
        summary = f"Seeing {wanted} at {conf:.2f} confidence. No color box for a direction."
    elif wanted:
        summary = f"Looking for {wanted}. It is not in the frame. Camera {cam_fps:.0f} fps."
    else:
        bits = []
        for item in primaries:
            if not item["seen"]:
                text = f"{item['name']} is not in the frame"
            else:
                text = f"{item['name']} is in frame at {item['conf']:.2f}"
                yaw = (item["relative"] or {}).get("yaw_deg")
                if yaw is not None:
                    text += f", yaw {yaw}°"
            bits.append(text[0].upper() + text[1:])
        summary = ". ".join(bits) + f". Camera {cam_fps:.0f} fps. Vision {fps:.0f} fps."
        summary = summary[0].upper() + summary[1:]
    return {
        "target": wanted,
        "matched": hit,
        "camera": cam,
        "model": ready,
        "camera_fps": round(cam_fps, 1),
        "fps": round(fps, 1),
        "summary": summary,
        "flight": flight_snapshot(),
        "classes": scene,
        "primaries": primaries,
        "target_relative": target_relative,
        "detections": dets,
    }


def main():
    try:
        torch.set_num_interop_threads(1)  # before any PyTorch work; the detector is one thread's job
    except RuntimeError:
        pass
    threading.Thread(target=camera_loop, daemon=True).start()
    threading.Thread(target=flight_status_loop, daemon=True).start()
    threading.Thread(target=infer_loop, daemon=True).start()
    threading.Thread(target=flight_publish_loop, daemon=True).start()
    server = ThreadingHTTPServer((HOST, PORT), Handler)
    print(f"http://{HOST}:{PORT}/", flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
