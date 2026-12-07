"""Duck mission on birdie: rise, hold, turn slowly until the duck is seen, face it, creep to it, stop, come down.

Built on the flown tests: hold_test's flight (altitude PID, velocity hold, landing) and the turn
test's slow turn with the velocity integral frozen. The approach asks the velocity loop for a small
forward speed instead of zero. Detections come from the laptop's YOLO page on
/drone_vision/yolo_detection: [class, conf, cx, cy, error_x (-1 left .. +1 right), error_y, box w,
box h, range code (1 in range, 2 too far, 3 close, 4 at the edge)]. The approach stops at whichever
comes first: the set distance (measured by the flow), the detector's "close", or the time limit.

Usage (inside ros2-mavros):
  python3 -m drone_vision.velocity_hold.duck_test [--yaw-rate 0.15] [--approach 0.05] [--approach-dist 0.3]
      [--approach-max 12] [--ignore-close]
  python3 -m drone_vision.velocity_hold.duck_test --monitor   # print detections, never command the drone
"""

import time
from math import degrees, tau
from time import monotonic

from std_msgs.msg import Float32MultiArray

from drone_vision.velocity_hold import altitude_test as base
from drone_vision.velocity_hold import hold_test

DUCK_TOPIC = "/drone_vision/yolo_detection"
DUCK_MAX_AGE_S = 0.8      # older detections count as "not seen" (the page sends ~10 a second)
CENTERED = 0.18           # |error_x| below this is centered (same as the old mission)
OFF_CENTER = 0.35         # during the approach, further off than this -> stop and re-center
CENTERED_S = 0.4          # centered this long -> start the approach
LOST_S = 1.0              # duck gone this long -> search again (or stop, during the approach)
TURN_GAIN = 0.5           # rad/s of turn per unit of image error while centering
NAMES = {1: "in range", 2: "too far", 3: "close", 4: "at the edge"}


class DuckTest(hold_test.HoldTest):
    """Hover tasks: settle -> search -> center -> approach -> stop -> down."""

    def __init__(self, args):
        super().__init__(args)
        args.hover = args.settle + tau / args.yaw_rate + args.approach_max + args.face + 30.0  # backstop only
        self.duck, self.duck_time = None, 0.0
        self.task = "settle"
        self.task_start = None
        self.searched = 0.0       # rad turned while searching
        self.approached = 0.0     # s spent creeping forward
        self.approach_m = 0.0     # m crept forward, from the flow
        self.centered_since = None
        self.lost_since = None
        self.create_subscription(Float32MultiArray, DUCK_TOPIC, self.on_duck, 10)
        self.duck_csv = base.LOG_DIR / f"duck-{time.strftime('%Y%m%d-%H%M%S')}.csv"
        self.duck_csv.write_text(f"# {vars(args)}\n"
                                 "t,phase,task,seen,code,error_x,box_h,age,hold_yaw,imu_yaw,searched,approached,approach_m\n")
        close = "" if args.ignore_close else " or when the detector says close"
        self.log(f"duck test: hold {args.settle:.0f} s, search left at {degrees(args.yaw_rate):.0f} deg/s, "
                 f"creep at {args.approach:.2f} m/s, stop after {args.approach_dist:.2f} m{close} "
                 f"(at most {args.approach_max:.0f} s), hold {args.face:.0f} s, then down")

    # --- detections ----------------------------------------------------------------

    def on_duck(self, msg):
        self.duck, self.duck_time = [float(v) for v in msg.data], monotonic()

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
        side = "right" if d[1] > CENTERED else "left" if d[1] < -CENTERED else "centered"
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
                self.set_task(now, "search", "searching to the left")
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
            elif duck:
                code, error, _ = duck
                rate = self.turn_toward(error)
                if code == 3 and abs(error) <= CENTERED and not self.args.ignore_close:
                    self.set_task(now, "stop", "duck is already close")
                elif abs(error) <= CENTERED and code in (1, 2):
                    self.centered_since = self.centered_since or now
                    if now - self.centered_since >= CENTERED_S:
                        self.set_task(now, "approach", f"centered (error {error:+.2f}), creeping toward it")
                else:
                    self.centered_since = None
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
                code, error, _ = duck
                rate = self.turn_toward(error)
                if code == 3 and not self.args.ignore_close:
                    self.set_task(now, "stop", f"duck is close (box {100 * duck[2]:.0f}% tall), "
                                               f"after {self.approach_m:.2f} m")
                elif abs(error) > OFF_CENTER:
                    self.set_task(now, "center", f"duck off to the side (error {error:+.2f}), re-centering")
        elif self.task == "stop" and now - self.task_start >= self.args.face:
            self.go("down", f"stopped at the duck for {self.args.face:.0f} s")

        self.hold_yaw += rate * dt
        self.freeze_i = self.task in ("search", "center")   # keep the learned trim, don't learn while turning
        return roll, pitch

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
                      f"{self.yaw:.4f},{self.searched:.3f},{self.approached:.2f},{self.approach_m:.3f}\n")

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
    p.add_argument("--approach", type=float, default=0.05, help="forward speed while creeping to the duck, m/s")
    p.add_argument("--approach-dist", type=float, default=0.30, help="stop after creeping this far, m (from the flow)")
    p.add_argument("--approach-max", type=float, default=12.0, help="longest approach, s (backup for the distance)")
    p.add_argument("--ignore-close", action="store_true", help="don't stop on the detector's 'close'; use the distance")
    p.add_argument("--face", type=float, default=3.0, help="seconds stopped at the duck before coming down")
    return p


def main():
    base.run(DuckTest, base.parse_args(make_parser()))


if __name__ == "__main__":
    main()
