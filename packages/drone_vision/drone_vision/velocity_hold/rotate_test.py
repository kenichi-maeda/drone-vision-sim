"""Turn test on birdie: rise, hold, turn slowly to the left (360 deg by default), hold, come down.

It is hold_test's flight (altitude PID + velocity hold from liftoff); during the hover the held
heading is rotated slowly. While turning, the velocity integral keeps the trim it learned before
the turn but stops learning (--turn-i learn lets it keep learning). At the end of the turn it logs
the commanded turn against what the IMU and the camera flow measured.

Usage (inside ros2-mavros):
  python3 -m drone_vision.velocity_hold.rotate_test [--yaw-rate 0.3] [--turn-deg 360] [--settle 3] [--after 3]
      [--turn-i freeze|learn]

The hover lasts --settle + one turn + --after seconds. Altitude and velocity-hold flags work as in
hold_test. Logs go to /tmp/alt-test/.
"""

from math import atan2, cos, degrees, radians, sin

from drone_vision.velocity_hold import altitude_test as base
from drone_vision.velocity_hold import hold_test


def wrap(angle):
    """The same angle between -pi and pi."""
    return atan2(sin(angle), cos(angle))


class RotateTest(hold_test.HoldTest):
    def __init__(self, args):
        super().__init__(args)
        self.full_turn = radians(args.turn_deg)
        turn_s = self.full_turn / args.yaw_rate
        args.hover = args.settle + turn_s + args.after
        self.commanded = 0.0      # rad turned by the setpoint so far
        self.imu_turned = 0.0     # rad turned by the IMU heading since the turn started
        self.prev_imu_yaw = None
        self.flow_at_start = None
        self.turn_done = False
        self.log(f"turn test: hold {args.settle:.0f} s, turn {args.turn_deg:.0f} deg left at "
                 f"{degrees(args.yaw_rate):.0f} deg/s ({turn_s:.0f} s), hold {args.after:.0f} s, "
                 f"velocity integral {'frozen' if args.turn_i == 'freeze' else 'learning'} while turning")

    def attitude(self, now, height, dt):
        roll, pitch = super().attitude(now, height, dt)
        if self.phase != "hover" or self.turn_done or now - self.phase_start < self.args.settle:
            return roll, pitch

        if self.prev_imu_yaw is None:  # first turning tick
            self.prev_imu_yaw = self.yaw
            self.flow_at_start = self.turned
            self.freeze_i = self.args.turn_i == "freeze"
            self.log("turn started")
        self.imu_turned += wrap(self.yaw - self.prev_imu_yaw)
        self.prev_imu_yaw = self.yaw

        step = min(self.args.yaw_rate * dt, self.full_turn - self.commanded)
        self.hold_yaw += step
        self.commanded += step
        if self.commanded >= self.full_turn - 1e-9:
            self.turn_done = True
            self.freeze_i = False
            self.log(f"turn done: commanded {degrees(self.commanded):.0f} deg, "
                     f"IMU {degrees(self.imu_turned):.0f} deg, "
                     f"flow {degrees(self.turned - self.flow_at_start):.0f} deg")
        return roll, pitch

    def record(self, now, height):
        super().record(now, height)
        if self.prev_imu_yaw is not None and not self.turn_done and now - self.last_print < 0.01:
            self.log(f"   turning: commanded {degrees(self.commanded):.0f} deg, IMU {degrees(self.imu_turned):.0f} deg")


def make_parser():
    p = hold_test.make_parser()
    p.description = "Turn test: rise, hold, slow turn to the left, hold, come down."
    p.add_argument("--yaw-rate", type=float, default=0.3, help="rad/s; 0.3 is about 17 deg/s, 21 s per 360")
    p.add_argument("--turn-deg", type=float, default=360.0, help="how far to turn, deg")
    p.add_argument("--turn-i", choices=("freeze", "learn"), default="freeze",
                   help="velocity integral while turning (learn let a wobble grow on 2026-12-06)")
    p.add_argument("--settle", type=float, default=3.0, help="seconds of hover before the turn")
    p.add_argument("--after", type=float, default=3.0, help="seconds of hover after the turn")
    return p


def main():
    base.run(RotateTest, base.parse_args(make_parser()))


if __name__ == "__main__":
    main()
