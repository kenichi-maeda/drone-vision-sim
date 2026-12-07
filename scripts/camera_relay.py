#!/usr/bin/env python3
"""Show birdie's camera in Mission Control without the YOLO page.

Mission Control's camera block reads http://127.0.0.1:8091 (/frame.jpg or /stream). This reads the camera
from birdie's rosbridge (forwarded to ws://127.0.0.1:9001 by an SSH tunnel) and serves the
newest frame there. Needs websocket-client.

  ssh -N -L 127.0.0.1:9001:127.0.0.1:9001 birdie      # tunnel, leave running
  python3 scripts/camera_relay.py [--fps 5]            # then open Mission Control
"""

import argparse
import base64
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from websocket import create_connection

TOPIC = "/birdie/camera_node/image/compressed"
latest = {"jpeg": None, "time": 0.0, "count": 0}


def camera_loop(bridge, fps):
    """Keep one rosbridge subscription open, asking for at most `fps` frames a second."""
    while True:
        try:
            ws = create_connection(bridge, timeout=10)
            ws.send(json.dumps({"op": "subscribe", "topic": TOPIC, "type": "sensor_msgs/msg/CompressedImage",
                                "throttle_rate": int(1000 / fps), "queue_length": 1}))
            print(f"subscribed to {TOPIC} at up to {fps} fps", flush=True)
            while True:
                msg = json.loads(ws.recv())
                if msg.get("op") == "publish":
                    latest["jpeg"] = base64.b64decode(msg["msg"]["data"])
                    latest["time"] = time.monotonic()
                    latest["count"] += 1
        except Exception as error:  # noqa: BLE001 - keep retrying until the tunnel is back
            print(f"camera link: {error!r}; retrying in 2 s (is the tunnel to port 9001 open?)", flush=True)
            time.sleep(2)


seen_requests = set()


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        key = (self.path.split("?")[0], self.headers.get("Origin") or self.headers.get("Referer"))
        if key not in seen_requests:  # show who asks for what, once each
            seen_requests.add(key)
            print(f"request {key[0]} from {key[1] or 'a direct browser visit'}", flush=True)
        jpeg = latest["jpeg"]
        if self.path.startswith("/frame.jpg") and jpeg:
            self.send_jpeg(jpeg)
        elif self.path.startswith("/stream") and jpeg:
            self.stream()
        elif self.path.startswith("/status"):
            age = time.monotonic() - latest["time"] if jpeg else None
            body = json.dumps({"camera_ok": age is not None and age < 2.0, "frames": latest["count"]}).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(body)
        elif self.path in ("/", "/index.html"):
            page = ("<html><body style='margin:0;background:#000'>"
                    "<img id=f style='width:100%'><script>"
                    "setInterval(()=>{f.src='/frame.jpg?'+Date.now()},200)</script></body></html>")
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.end_headers()
            self.wfile.write(page.encode())
        else:
            self.send_response(503)  # no frame yet
            self.end_headers()

    def send_jpeg(self, jpeg):
        self.send_response(200)
        self.send_header("Content-Type", "image/jpeg")
        self.send_header("Content-Length", str(len(jpeg)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(jpeg)

    def stream(self):
        """MJPEG: one long response that keeps sending the newest frame."""
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        sent = None
        try:
            while True:
                jpeg = latest["jpeg"]
                if jpeg is not sent:
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpeg + b"\r\n")
                    self.wfile.flush()
                    sent = jpeg
                time.sleep(0.05)
        except (BrokenPipeError, ConnectionResetError):
            return

    def log_message(self, *args):  # keep the terminal quiet
        pass


def status_loop():
    last = 0
    while True:
        time.sleep(5)
        age = time.monotonic() - latest["time"] if latest["jpeg"] else None
        new = latest["count"] - last
        last = latest["count"]
        state = "no frames yet" if age is None else f"{new / 5:.1f} fps, newest {age:.1f} s old"
        print(f"camera relay: {state}", flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--fps", type=float, default=5.0, help="frames per second asked from rosbridge")
    p.add_argument("--bridge", default="ws://127.0.0.1:9001")
    p.add_argument("--port", type=int, default=8091)
    a = p.parse_args()
    threading.Thread(target=camera_loop, args=(a.bridge, a.fps), daemon=True).start()
    threading.Thread(target=status_loop, daemon=True).start()
    print(f"serving http://127.0.0.1:{a.port}/frame.jpg (and a live view at /)", flush=True)
    ThreadingHTTPServer(("127.0.0.1", a.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
