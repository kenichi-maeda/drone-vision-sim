"""Duck mission on birdie: rise, hold, turn slowly until the duck is seen, face it, creep to it, stop, come down.

Built on the flown tests: hold_test's flight (altitude PID, velocity hold, landing) and the turn
test's slow turn with the velocity integral frozen. The approach asks the velocity loop for a small
forward speed instead of zero. Detections come from the laptop's YOLO page on
/drone_vision/yolo_detection: [class, conf, cx, cy, error_x (-1 left .. +1 right), error_y, box w,
box h, range code (1 in range, 2 too far, 3 close, 4 at the edge)]. The approach stops at whichever
comes first: the set distance (measured by the flow), the detector's "close", or the time limit.

Usage (inside ros2-mavros):
  python3 -m drone_vision.velocity_hold.duck_test [--yaw-rate 0.15] [--approach 0.08] [--approach-dist 0.61]
      [--approach-max 20] [--ignore-close] [--trim]
  python3 -m drone_vision.velocity_hold.duck_test --monitor   # print detections, never command the drone
"""

import time
from collections import deque
from math import degrees, tau
from statistics import median
from time import monotonic

import cv2
import numpy as np
from std_msgs.msg import Float32MultiArray

from drone_vision.velocity_hold import altitude_test as base
from drone_vision.velocity_hold import hold_test

DUCK_TOPIC = "/drone_vision/yolo_detection"
DUCK_MAX_AGE_S = 0.8      # older detections count as "not seen" (the page sends ~10 a second)
CENTERED_S = 0.4          # centered this long -> steady
STEADY_S = 1.5            # still, no turning, before creeping: the turn's fake sideways flow dies out first
LOST_S = 1.0              # duck gone this long -> search again (or stop, during the approach)
TURN_GAIN = 0.5           # rad/s of turn per unit of image error while centering
NAMES = {1: "in range", 2: "too far", 3: "close", 4: "at the edge"}
DASH_VFOV_DEG = 110.0     # the YOLO page straightens the fisheye with this model (yolo-dashboard/server.py)
MASK_MARGIN = 0.5         # grow the duck's box by this share of its size on each side (the box arrives late)


def straight_to_raw(width, height):
    """Map from the YOLO page's straightened picture (fractions) to raw camera pixels of this size."""
    f = (height / 2.0) / np.radians(DASH_VFOV_DEG / 2.0)
    K = np.array([[f, 0.0, width / 2.0], [0.0, f, height / 2.0], [0.0, 0.0, 1.0]])
    D = np.zeros((4, 1))
    new = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(K, D, (width, height), np.eye(3), balance=0.0)

    def to_raw(fx, fy):
        x = (np.asarray(fx) * width - new[0, 2]) / new[0, 0]
        y = (np.asarray(fy) * height - new[1, 2]) / new[1, 1]
        pts = np.stack([x, y], axis=-1).reshape(-1, 1, 2).astype(np.float64)
        return cv2.fisheye.distortPoints(pts, K, D).reshape(-1, 2)
    return to_raw


def block_box(floor, to_raw, cx, cy, w, h, margin=MASK_MARGIN):
    """Floor mask with the box (straightened-picture fractions, grown by margin) blocked out."""
    w, h = w * (1 + 2 * margin), h * (1 + 2 * margin)
    edge = np.linspace(-0.5, 0.5, 9)
    xs = np.concatenate([cx + edge * w, cx + edge * w, np.full(9, cx - w / 2), np.full(9, cx + w / 2)])
    ys = np.concatenate([np.full(9, cy - h / 2), np.full(9, cy + h / 2), cy + edge * h, cy + edge * h])
    raw = to_raw(np.clip(xs, 0, 1), np.clip(ys, 0, 1))
    rows, cols = floor.shape
    x0, y0 = np.clip(np.floor(raw.min(axis=0)).astype(int), 0, [cols, rows])
    x1, y1 = np.clip(np.ceil(raw.max(axis=0)).astype(int), 0, [cols, rows])
    mask = floor.copy()
    mask[y0:y1, x0:x1] = 0
    return mask


class DuckTest(hold_test.HoldTest):
    """Hover tasks: settle -> search -> center -> steady -> approach -> stop -> down.

    No turning while creeping: a turn reads partly as sideways motion in the flow, and the hold
    swayed chasing it (2026-12-07). The velocity integral is frozen only while turning (search,
    center); it learns while still or creeping straight, which cancels a slow sideways slide.
    """

    def __init__(self, args):
        super().__init__(args)
        args.hover = args.settle + tau / args.yaw_rate + args.approach_max + args.face + 30.0  # backstop only
        self.duck, self.duck_time = None, 0.0
        self.boxes = deque(maxlen=3)   # box heights of the last detections, for a steady 'close'
        self.task = "settle"
        self.task_start = None
        self.searched = 0.0       # rad turned while searching
        self.approached = 0.0     # s spent creeping forward
        self.approach_m = 0.0     # m crept forward, from the flow
        self.centered_since = None
        self.lost_since = None
        self.floor_mask, self.to_raw = None, None
        self.masked = 0.0         # share of the flow's floor area blocked by the duck's box
        self.create_subscription(Float32MultiArray, DUCK_TOPIC, self.on_duck, 10)
        self.duck_csv = base.LOG_DIR / f"duck-{time.strftime('%Y%m%d-%H%M%S')}.csv"
        self.duck_csv.write_text(f"# {vars(args)}\n"
                                 "t,phase,task,seen,code,error_x,box_h,age,hold_yaw,imu_yaw,searched,approached,approach_m,"
                                 "masked\n")
        if args.mask_duck:
            self.log("flow ignores the duck's box (--mask-duck)")
        close = "" if args.ignore_close else (
            f" or when the duck is {100 * args.close_box:.0f}% of the picture tall" if args.close_box > 0
            else " or when the detector says close")
        self.log(f"duck test: hold {args.settle:.0f} s, search left at {degrees(args.yaw_rate):.0f} deg/s, "
                 f"creep at {args.approach:.2f} m/s, stop after {args.approach_dist:.2f} m{close} "
                 f"(at most {args.approach_max:.0f} s), hold {args.face:.1f} s, then down")

    # --- flow ----------------------------------------------------------------------

    def run_flow(self, data, stamp, height, roll, pitch, queued):
        """With --mask-duck, block the duck's latest box out of the flow's floor area for this frame."""
        flow = self.flow
        if self.args.mask_duck and flow is not None and not self.args.lock:
            if self.floor_mask is None:
                self.floor_mask = flow._mask
                rows, cols = self.floor_mask.shape
                self.to_raw = straight_to_raw(cols, rows)
            d = self.duck
            if d is not None and len(d) >= 9 and monotonic() - self.duck_time <= DUCK_MAX_AGE_S:
                flow._mask = block_box(self.floor_mask, self.to_raw, d[2], d[3], d[6], d[7])
            else:
                flow._mask = self.floor_mask
            self.masked = 1.0 - np.count_nonzero(flow._mask) / max(1, np.count_nonzero(self.floor_mask))
        super().run_flow(data, stamp, height, roll, pitch, queued)

    # --- detections ----------------------------------------------------------------

    def on_duck(self, msg):
        self.duck, self.duck_time = [float(v) for v in msg.data], monotonic()
        if len(self.duck) >= 9:
            self.boxes.append(self.duck[7])

    def is_close(self, duck):
        """Close enough to stop: our box threshold (median of the last 3 detections), or the page's code 3."""
        if self.args.ignore_close:
            return False
        if self.args.close_box > 0:
            return len(self.boxes) == self.boxes.maxlen and median(self.boxes) >= self.args.close_box
        return duck[0] == 3

    def seen(self, now):
        """(code, error_x, box_h) of a fresh detection, or None."""
        d = self.duck
        if d is None or len(d) < 9 or now - self.duck_time > DUCK_MAX_AGE_S or round(d[8]) not in NAMES:
            return None
        return round(d[8]), d[4], d[7]

    def describe(self, now):
        d = self.seen(now)
        if d is None:
            return "not seen" + (f", last one {now - self.duck_time:.1f} s ago" if self.duck else "")
        tol = self.args.center_tol
        side = "right" if d[1] > tol else "left" if d[1] < -tol else "centered"
        return f"seen, {NAMES[d[0]]}, {side} (error {d[1]:+.2f}), box {100 * d[2]:.0f}% of the picture tall"

    # --- mission -------------------------------------------------------------------

    def speed_target(self, now):
        """Creep forward only while approaching; otherwise stop (0)."""
        return (self.args.approach, 0.0) if self.task == "approach" else (0.0, 0.0)

    def attitude(self, now, height, dt):
        roll, pitch = super().attitude(now, height, dt)
        if self.phase != "hover":
            return roll, pitch
        if self.task_start is None:
            self.task_start = self.phase_start
        duck = self.seen(now)
        rate = 0.0
        self.lost_since = None if duck else (self.lost_since or now)
        lost = self.lost_since is not None and now - self.lost_since > LOST_S

        if self.task == "settle":
            if now - self.task_start >= self.args.settle:
                self.after_settle(now)
        elif self.task == "search":
            if duck:
                self.set_task(now, "center", f"duck seen ({self.describe(now)}), turning toward it")
            elif self.searched >= tau:
                self.go("down", "full circle and no duck")
            else:
                rate = self.args.yaw_rate
                self.searched += rate * dt
        elif self.task == "center":
            if lost:
                self.set_task(now, "search", f"duck lost for {LOST_S:.0f} s, searching again")
            elif now - self.task_start >= self.args.center_max:
                self.go("down", f"could not center the duck in {self.args.center_max:.0f} s")
            elif duck:
                _, error, _ = duck
                rate = self.turn_toward(error)
                if self.is_close(duck) and abs(error) <= self.args.center_tol:
                    self.set_task(now, "stop", "duck is already close")
                elif abs(error) <= self.args.center_tol:
                    self.centered_since = self.centered_since or now
                    if now - self.centered_since >= CENTERED_S:
                        self.set_task(now, "steady", f"centered (error {error:+.2f}), holding still before creeping")
                else:
                    self.centered_since = None
        elif self.task == "steady":
            if lost:
                self.set_task(now, "search", f"duck lost for {LOST_S:.0f} s, searching again")
            elif duck and abs(duck[1]) > self.args.approach_tol:
                self.set_task(now, "center", f"duck off to the side (error {duck[1]:+.2f}), re-centering")
            elif now - self.task_start >= STEADY_S:
                self.set_task(now, "approach", "creeping straight toward it")
        elif self.task == "approach":
            self.approached += dt
            vx, _, valid = self.velocity(now)
            if valid:
                self.approach_m += vx * dt
            if self.approach_m >= self.args.approach_dist:
                self.set_task(now, "stop", f"crept {self.approach_m:.2f} m (set distance)")
            elif lost:
                self.set_task(now, "stop", f"duck lost for {LOST_S:.0f} s during the approach")
            elif self.approached >= self.args.approach_max:
                self.set_task(now, "stop", f"approach time limit ({self.args.approach_max:.0f} s)")
            elif duck:
                code, error, _ = duck   # no turning while creeping
                if self.is_close(duck):
                    self.set_task(now, "stop", f"duck is close (box {100 * median(self.boxes):.0f}% tall), "
                                               f"after {self.approach_m:.2f} m")
                elif abs(error) > self.args.approach_tol:
                    self.set_task(now, "center", f"duck off to the side (error {error:+.2f}), re-centering")
        elif self.task == "stop" and now - self.task_start >= self.args.face:
            self.go("down", f"stopped at the duck for {self.args.face:.1f} s")

        self.hold_yaw += rate * dt
        # don't learn while turning (the turn reads as sideways motion) or at the duck (it fills the floor view)
        self.freeze_i = self.task in ("search", "center", "stop")
        return roll, pitch

    def after_settle(self, now):
        self.set_task(now, "search", "searching to the left")

    def turn_toward(self, error):
        """Yaw rate that turns toward the duck (error > 0: duck on the right, so turn right)."""
        return max(-self.args.yaw_rate, min(self.args.yaw_rate, -error * TURN_GAIN))

    def set_task(self, now, task, reason):
        self.log(f"task {self.task} -> {task}: {reason}")
        self.task, self.task_start = task, now
        self.centered_since = None

    # --- logging -------------------------------------------------------------------

    def record(self, now, height):
        super().record(now, height)
        if self.phase == "wait":
            return
        self.write_duck(now)
        if now - self.last_print < 0.01:
            crept = f", crept {self.approach_m:.2f} m" if self.task in ("approach", "stop") else ""
            self.log(f"   duck: {self.describe(now)} | task {self.task}{crept}")

    def write_duck(self, now):
        d = self.seen(now)
        age = now - self.duck_time if self.duck else -1.0
        with self.duck_csv.open("a") as out:
            out.write(f"{now:.3f},{self.phase},{self.task},{int(d is not None)},{d[0] if d else 0},"
                      f"{d[1] if d else 0.0:.3f},{d[2] if d else 0.0:.3f},{age:.2f},{self.hold_yaw:.4f},"
                      f"{self.yaw:.4f},{self.searched:.3f},{self.approached:.2f},{self.approach_m:.3f},"
                      f"{self.masked:.3f}\n")

    def tick(self):
        super().tick()
        now = monotonic()
        if self.args.monitor and now - self.last_print < 0.01:   # monitor printed its line just now
            self.write_duck(now)
            self.log(f"   duck: {self.describe(now)}")


def make_parser():
    p = hold_test.make_parser()
    p.description = "Duck mission: rise, hold, slow search turn, face the duck, creep to it, stop, come down."
    p.add_argument("--yaw-rate", type=float, default=0.15, help="rad/s while searching/centering (0.15 = 9 deg/s)")
    p.add_argument("--settle", type=float, default=3.0, help="seconds of hover before searching")
    p.add_argument("--approach", type=float, default=0.08, help="forward speed while creeping to the duck, m/s")
    p.add_argument("--approach-dist", type=float, default=0.61, help="stop after creeping this far, m (0.61 = 2 ft, from the flow)")
    p.add_argument("--approach-max", type=float, default=20.0, help="longest approach, s (backup for the distance)")
    p.add_argument("--ignore-close", action="store_true", help="never stop on 'close'; use the distance")
    p.add_argument("--close-box", type=float, default=0.18,
                   help="close = duck box this share of the picture tall (median of 3); 0 = the page's own close (10%%)")
    p.add_argument("--face", type=float, default=0.5, help="seconds stopped at the duck before coming down")
    p.add_argument("--center-tol", type=float, default=0.25,
                   help="duck this close to the middle (-1..1 across the picture) is centered enough to creep")
    p.add_argument("--center-max", type=float, default=10.0,
                   help="longest centering, s; then come down instead of turning back and forth")
    p.add_argument("--mask-duck", action="store_true",
                   help="flow ignores the duck's box (points on the duck aren't floor and give wrong speeds)")
    p.add_argument("--approach-tol", type=float, default=0.5,
                   help="while creeping, re-center only if the duck is further off than this")
    return p


def main():
    base.run(DuckTest, base.parse_args(make_parser()))


if __name__ == "__main__":
    main()
