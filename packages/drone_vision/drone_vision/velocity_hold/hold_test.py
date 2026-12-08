"""Horizontal velocity-hold test on birdie: the altitude test's flight, plus camera flow -> roll/pitch.

It holds velocity from liftoff (or after --level seconds of level flight, to see the natural drift)
for the rest of the flight (climb, hover, descent). Flow needs 10 cm of height, so the first moments
after liftoff are uncorrected either way. Everything else (takeoff, altitude PID, safety checks, landing) is altitude_test.

Usage (inside ros2-mavros):
  python3 -m drone_vision.velocity_hold.hold_test [--vKp 0.15] [--vKi 0.10] [--vKd 0]
      [--level 0] [--hover 10] [--max-tilt 0.05] [--tilt-deg 60] [--pitch-sign 1] [--roll-sign 1]
  python3 -m drone_vision.velocity_hold.hold_test --monitor   # measure only: carry it by hand

Altitude flags (--K, --Kp, ...) work as in altitude_test. Logs go to /tmp/alt-test/.
"""

import threading
import time
from math import cos, degrees, hypot, sin
from time import monotonic

import cv2
import numpy as np
from sensor_msgs.msg import CompressedImage

from drone_vision.velocity_hold import altitude_test as base
from drone_vision.velocity_hold.control import PID
from drone_vision.velocity_hold.flow import (
    CameraModel,
    FlowConfig,
    FlowEstimator,
    FlowResult,
)
from drone_vision.velocity_hold.keyframe import KeyframeTracker

FLOW_FPS = 15.0           # frames per second given to the flow
FLOW_TIMEOUT_S = 0.5      # older flow counts as missing (a Pi frame takes ~140 ms, sometimes 300+)
GAP_RESET_S = 1.0         # no valid flow this long -> forget the integral (camera frozen, bare floor, ...)
CAMERA_TIMEOUT_S = 1.0    # no frame this long before arming -> refuse


class HoldTest(base.AltitudeTest):
    def __init__(self, args):
        super().__init__(args)
        a = args
        tilt = a.max_tilt
        self.forward = PID(a.vKp, a.vKi, a.vKd, 0.0, out_min=-tilt, out_max=tilt)  # -> pitch
        self.left = PID(a.vKp, a.vKi, a.vKd, 0.0, out_min=-tilt, out_max=tilt)     # -> roll
        self.holding = False
        self.fast_since = None
        self.liftoff_time = None
        self.last_valid = None    # last time the hold had fresh valid flow
        self.freeze_i = False     # rotate_test sets this while turning: P still acts, I keeps its value
        self.pose, self.pose_time = None, 0.0   # --lock: keyframe position (KeyframeResult)
        self.lock_target = None   # --lock: (x, y) of the spot to hold, set when the hover starts
        self.v_des = (0.0, 0.0)   # --lock: speed asked of the velocity loop, m/s forward/left

        # Flow runs on its own thread on the newest frame, so the 20 Hz control loop never waits
        self.flow = None
        self.result, self.result_time, self.flow_ms = None, 0.0, 0.0
        self.image_time = self.last_frame = 0.0
        self.images = 0           # camera frames received, used or not
        self.job = None
        self.job_lock = threading.Lock()
        self.job_ready = threading.Event()
        self.frames = self.valid_frames = 0
        self.moved_fwd = self.moved_left = self.turned = 0.0
        self.last_stamp = None

        self.decode = cv2.IMREAD_GRAYSCALE if a.full_frame else cv2.IMREAD_REDUCED_GRAYSCALE_2
        cv2.setNumThreads(a.cv_threads)  # the Pi's cores are busy with MAVROS, the camera and rosbridge
        self.create_subscription(CompressedImage, f"/{base.ROBOT}/camera_node/image/compressed",
                                 self.on_image, base.qos_profile_sensor_data)
        threading.Thread(target=self.flow_loop, name="flow", daemon=True).start()

        self.hold_csv = base.LOG_DIR / f"hold-{time.strftime('%Y%m%d-%H%M%S')}.csv"
        self.hold_csv.write_text(f"# {vars(a)}\n"
                                 "t,phase,holding,height,vx,vy,valid,inliers,flow_age,flow_ms,"
                                 "roll_cmd,pitch_cmd,fwd_p,fwd_i,left_p,left_i,moved_fwd,moved_left,imu_yaw,flow_yaw_rate,i_frozen,"
                                 "lock_x,lock_y,lock_dist,v_des_x,v_des_y,rekeys\n")
        self.log(f"hold test: flow tilt {a.tilt_deg} deg, {'full' if a.full_frame else 'half'}-size frames, "
                 f"level {a.level:.0f} s then hold, log {self.hold_csv}")
        if a.lock:
            self.log(f"position lock ON: holds the spot where the hover starts, return speed up to {a.lock_speed} m/s")

    # --- camera and flow -----------------------------------------------------------

    def on_image(self, msg):
        """Queue the newest frame for the flow (only while airborne, or always in --monitor)."""
        now = monotonic()
        self.image_time = now
        self.images += 1
        height = self.height()
        airborne = self.args.monitor or (self.flying and self.phase in ("climb", "hover", "down"))
        if height is None or not airborne or now - self.last_frame < 1.0 / FLOW_FPS:
            if self.flow is None:  # build the floor mask on the ground, before any flight
                self.queue(msg, height or 0.0, now)
            return
        self.last_frame = now
        self.queue(msg, height, now)

    def queue(self, msg, height, now):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self.job_lock:
            self.job = (bytes(msg.data), stamp, height, self.roll, self.pitch, now)
        self.job_ready.set()

    def flow_loop(self):
        while True:
            self.job_ready.wait()
            self.job_ready.clear()
            with self.job_lock:
                job, self.job = self.job, None
            if job is None:
                continue
            try:
                self.run_flow(*job)
            except Exception as error:  # noqa: BLE001 - one bad frame must not stop the flow
                self.get_logger().warn(f"flow frame failed: {error!r}")

    def run_flow(self, data, stamp, height, roll, pitch, queued):
        start = monotonic()
        gray = cv2.imdecode(np.frombuffer(data, np.uint8), self.decode)
        if gray is None:
            return
        if self.flow is None:
            h, w = gray.shape
            camera = CameraModel.front(self.args.tilt_deg, w, h)
            config = FlowConfig.for_reduced(1 if self.args.full_frame else 2)
            self.flow = KeyframeTracker(camera, config) if self.args.lock else FlowEstimator(camera, config)
            self.log(f"flow ready: camera {w}x{h}, floor mask built in {monotonic() - start:.1f} s")
            return
        if height < 0.10:
            return
        if self.args.lock:  # one keyframe pass gives both the position and the velocity
            k = self.flow.update(gray, stamp, height, roll, pitch)
            self.flow_ms = 1000 * (monotonic() - start)
            self.pose, self.pose_time = k, queued
            self.result, self.result_time = FlowResult(k.vel_valid, k.vx, k.vy, k.yaw_rate, k.num_inliers), queued
            self.frames += 1
            if k.valid:
                self.valid_frames += 1
                self.moved_fwd, self.moved_left, self.turned = k.x, k.y, k.yaw
            return
        result = self.flow.update(gray, stamp, height, roll, pitch)
        self.flow_ms = 1000 * (monotonic() - start)
        self.result, self.result_time = result, queued
        self.frames += 1
        self.add_distance(result, stamp)

    def add_distance(self, result, stamp):
        """Distance moved since the start, in the starting heading."""
        dt = 0.0 if self.last_stamp is None else stamp - self.last_stamp
        self.last_stamp = stamp
        if not result.valid or dt > 0.5:
            return
        self.valid_frames += 1
        self.turned += result.yaw_rate * dt
        c, s = cos(self.turned), sin(self.turned)
        self.moved_fwd += (result.vx * c - result.vy * s) * dt
        self.moved_left += (result.vx * s + result.vy * c) * dt

    def velocity(self, now):
        """(vx forward, vy left, valid) in m/s from the latest fresh flow."""
        r = self.result
        if r is None or now - self.result_time > FLOW_TIMEOUT_S or not r.valid:
            return 0.0, 0.0, False
        return r.vx, r.vy, True

    # --- flight --------------------------------------------------------------------

    def not_ready(self, now):
        if now - self.image_time > CAMERA_TIMEOUT_S:
            return "no camera frames"
        if self.flow is None:
            return "flow not ready yet (floor mask)"
        return None

    def attitude(self, now, height, dt):
        """Trim plus the velocity correction, kept inside the tilt limit."""
        corr_roll, corr_pitch = self.correction(now, height, dt)
        limit = self.args.max_tilt
        roll = max(-limit, min(limit, self.trim_roll + corr_roll))
        pitch = max(-limit, min(limit, self.base_pitch(height) + corr_pitch))
        return roll, pitch

    def correction(self, now, height, dt):
        """Level (0) for --level s after liftoff, then tilt against the measured velocity."""
        a = self.args
        vx, vy, valid = self.velocity(now)

        # Speed guard: sustained fast drift (e.g. a wrong tilt sign) -> land
        if self.phase in ("climb", "hover", "down") and valid and hypot(vx, vy) > a.guard:
            self.fast_since = self.fast_since or now
            if now - self.fast_since > 0.7:
                self.holding = False
                self.land(f"moving {hypot(vx, vy):.2f} m/s for 0.7 s")
                return 0.0, 0.0
        else:
            self.fast_since = None

        if self.flying and self.liftoff_time is None:
            self.liftoff_time = now
        hold = (self.phase in ("climb", "hover", "down") and self.liftoff_time is not None
                and now - self.liftoff_time >= a.level)
        if hold != self.holding:
            self.holding = hold
            self.forward.reset()
            self.left.reset()
            self.last_valid = now
            self.log("velocity hold ON" if hold else "velocity hold off (level)")
        if not hold:
            return 0.0, 0.0
        if not valid:
            # Short gap (slow frame): level for this sample but keep the integral.
            # Long gap: the old correction may be wrong now, so start over when flow returns.
            if self.last_valid is not None and now - self.last_valid > GAP_RESET_S:
                self.forward.reset()
                self.left.reset()
                self.last_valid = None
                self.log(f"no valid flow for {GAP_RESET_S:.0f} s: velocity integral reset")
            return 0.0, 0.0
        self.last_valid = now
        vdx, vdy = self.v_des = self.speed_target(now)
        kept = (self.forward.e_int, self.left.e_int)
        pitch = self.forward.step(vdx - vx, dt)  # nose down speeds up forward, so too fast forward -> nose up
        roll = -self.left.step(vdy - vy, dt)     # right side down speeds up to the right
        if self.freeze_i:  # use the integral as it is, but don't let it learn
            self.forward.e_int, self.left.e_int = kept
        return a.roll_sign * roll, a.pitch_sign * pitch

    def speed_target(self, now):
        """Speed for the velocity loop to hold, m/s forward/left: 0 (stop), the lock's return, or a mission's."""
        return self.lock_speed(now) if self.args.lock else (0.0, 0.0)

    def lock_speed(self, now):
        """--lock: a gentle speed back toward the locked spot, in the drone's heading (0 until locked)."""
        k = self.pose
        fresh = k is not None and k.valid and now - self.pose_time < FLOW_TIMEOUT_S
        if self.phase not in ("hover", "down") or not fresh:
            return 0.0, 0.0
        if self.lock_target is None:
            self.lock_target = (k.x, k.y)
            self.log(f"position locked at ({k.x:+.2f}, {k.y:+.2f}) m from where the camera first saw the floor")
        ex, ey = self.lock_target[0] - k.x, self.lock_target[1] - k.y   # in the lock's frame
        c, s = cos(k.yaw), sin(k.yaw)
        bx, by = c * ex + s * ey, -s * ex + c * ey                       # in the drone's heading
        speed = hypot(bx, by) * self.args.lock_kp
        scale = min(1.0, self.args.lock_speed / speed) if speed > 0 else 0.0
        return bx * self.args.lock_kp * scale, by * self.args.lock_kp * scale

    def lock_distance(self):
        if self.lock_target is None or self.pose is None:
            return 0.0
        return hypot(self.lock_target[0] - self.pose.x, self.lock_target[1] - self.pose.y)

    def record(self, now, height):
        super().record(now, height)
        if self.phase == "wait":
            return
        r = self.result
        vx, vy, valid = self.velocity(now)
        age = now - self.result_time if r else -1.0
        f, lf = self.forward, self.left
        with self.hold_csv.open("a") as out:
            out.write(f"{now:.3f},{self.phase},{int(self.holding)},{'' if height is None else f'{height:.3f}'},"
                      f"{vx:.3f},{vy:.3f},{int(valid)},{r.num_inliers if r else 0},{age:.3f},{self.flow_ms:.0f},"
                      f"{self.roll_cmd:.4f},{self.pitch_cmd:.4f},{f._p * f.err:.4f},{f._i * f.e_int:.4f},"
                      f"{lf._p * lf.err:.4f},{lf._i * lf.e_int:.4f},{self.moved_fwd:.3f},{self.moved_left:.3f},"
                      f"{self.yaw:.4f},{r.yaw_rate if r else 0.0:.4f},{int(self.freeze_i)},"
                      f"{self.pose.x if self.pose else 0.0:.3f},{self.pose.y if self.pose else 0.0:.3f},"
                      f"{self.lock_distance():.3f},{self.v_des[0]:.3f},{self.v_des[1]:.3f},"
                      f"{getattr(self.flow, 'rekeys', 0)}\n")
        if now - self.last_print < 0.01:  # just printed the altitude line
            self.log(f"   flow v fwd {vx:+.2f} left {vy:+.2f} m/s {'ok' if valid else '--'} | "
                     f"tilt roll {self.roll_cmd:+.3f} pitch {self.pitch_cmd:+.3f} | "
                     f"moved fwd {self.moved_fwd:+.2f} left {self.moved_left:+.2f} m | "
                     f"{'HOLD' if self.holding else 'level'}"
                     + (f" | {100 * self.lock_distance():.0f} cm from the locked spot" if self.lock_target else ""))

    # --- measure only ----------------------------------------------------------------

    def tick(self):
        if not self.args.monitor:
            super().tick()
            return
        now = monotonic()  # --monitor never sends a setpoint
        if now - self.last_print > 1.0:
            self.last_print = now
            r, h = self.result, self.height()
            v = f"v fwd {r.vx:+.2f} left {r.vy:+.2f} m/s" if r else "no flow yet"
            age = now - self.image_time
            camera = "camera: NO FRAMES YET" if not self.images else (
                f"camera {self.images} frames" + (f", NONE FOR {age:.0f} s" if age > 1.0 else ""))
            self.log(f"{v} | moved fwd {self.moved_fwd:+.2f} left {self.moved_left:+.2f} m, "
                     f"turned {degrees(self.turned):+.0f} deg | height {h if h is None else round(h, 2)} | "
                     f"{camera} | flow {self.frames} frames, {100 * self.valid_frames // max(1, self.frames)}% "
                     f"valid, {r.num_inliers if r else 0} inliers, {self.flow_ms:.0f} ms/frame"
                     + (f", {self.flow.rekeys} new references" if self.args.lock and self.flow else ""))


def make_parser():
    p = base.make_parser("Velocity-hold test: altitude test plus camera flow -> roll/pitch.")
    p.set_defaults(hover=10.0)
    p.add_argument("--vKp", type=float, default=0.15, help="velocity P: rad of tilt per m/s")
    p.add_argument("--vKi", type=float, default=0.10)  # 0.03 left a steady 0.045 m/s drift (2026-12-06)
    p.add_argument("--vKd", type=float, default=0.0)
    p.add_argument("--level", type=float, default=0.0, help="seconds of level flight after liftoff before the hold")
    p.add_argument("--max-tilt", type=float, default=0.05, help="rad, about 3 deg")
    p.add_argument("--guard", type=float, default=0.4, help="m/s; faster for 0.7 s -> land")
    p.add_argument("--tilt-deg", type=float, default=60.0, help="camera tilt below horizontal")
    p.add_argument("--pitch-sign", type=float, default=1.0, choices=(1.0, -1.0))
    p.add_argument("--roll-sign", type=float, default=1.0, choices=(1.0, -1.0))
    p.add_argument("--full-frame", action="store_true", help="flow on the full picture (slower)")
    p.add_argument("--cv-threads", type=int, default=1, help="OpenCV threads for the flow (0 = OpenCV default)")
    p.add_argument("--monitor", action="store_true", help="measure only, never command the drone")
    p.add_argument("--lock", action="store_true", help="hold the spot where the hover starts (keyframe tracking)")
    p.add_argument("--lock-kp", type=float, default=0.5, help="return speed per m of offset, 1/s")
    p.add_argument("--lock-speed", type=float, default=0.10, help="fastest return toward the spot, m/s")
    return p


def main():
    base.run(HoldTest, base.parse_args(make_parser()))


if __name__ == "__main__":
    main()
