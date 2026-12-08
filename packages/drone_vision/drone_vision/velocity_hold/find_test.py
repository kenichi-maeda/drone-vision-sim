"""Find mission on birdie: rise, hover and wait for a command from the YOLO page, then search for that
object, face it, creep to it, stop, come down.

Same flight as duck_test. The page's Find button publishes /drone_vision/command (std_msgs/String)
"<id> find <name>"; a new id is a new command. Only commands sent
once it hovers count (the page repeats its last one). Detections count only when their class
matches the object asked for.

Usage (inside ros2-mavros):
  python3 -m drone_vision.velocity_hold.find_test [--wait-max 15] [duck_test options]
Defaults: --trim, --approach-dist 1.5, --approach-max 25, target box masked from the flow (--no-mask to stop).
"""

from std_msgs.msg import String

from drone_vision.velocity_hold import altitude_test as base
from drone_vision.velocity_hold import duck_test

COMMAND_TOPIC = "/drone_vision/command"
CLASS_IDS = {"rubber duck": 32, "doll": 1, "ball": 2, "water bottle": 3}   # same as FLIGHT_IDS in yolo-dashboard/server.py
# --close-box is the duck's; taller objects fill the same share of the picture from farther away
CLOSE_SCALE = {"rubber duck": 1.0, "doll": 2.2, "ball": 0.8, "water bottle": 2.2}


class FindTest(duck_test.DuckTest):
    """Hover tasks: settle -> wait -> (find) search -> center -> steady -> approach -> stop -> down."""

    def __init__(self, args):
        super().__init__(args)
        args.hover += args.wait_max
        self.duck_close_box = args.close_box
        self.want = None          # object asked for
        self.last_id = None       # id of the newest command seen
        self.pending = None       # (verb, name) to act on in the control loop
        self.create_subscription(String, COMMAND_TOPIC, self.on_command, 10)
        self.log(f"find test: after {args.settle:.0f} s of hover, waits up to {args.wait_max:.0f} s for Find "
                 f"on the YOLO page ({', '.join(CLASS_IDS)})")

    def on_command(self, msg):
        parts = msg.data.split(maxsplit=2)
        if len(parts) < 2 or parts[0] == self.last_id:
            return
        self.last_id = parts[0]
        if self.phase == "hover":
            self.pending = (parts[1], parts[2] if len(parts) > 2 else "")
        else:
            self.log(f"command '{msg.data}' ignored: not hovering yet")

    def on_duck(self, msg):
        data = list(msg.data)
        if self.want is not None and len(data) >= 9 and round(data[0]) == CLASS_IDS[self.want]:
            super().on_duck(msg)

    def after_settle(self, now):
        self.set_task(now, "wait", "hovering, waiting for Find on the YOLO page")

    def attitude(self, now, height, dt):
        roll, pitch = super().attitude(now, height, dt)
        if self.phase != "hover":
            return roll, pitch
        command, self.pending = self.pending, None
        if command and command[0] == "find" and command[1] in CLASS_IDS:
            self.start_find(now, command[1])
        elif command:
            self.log(f"unknown command {command}, ignored")
        elif self.task == "wait" and now - self.task_start >= self.args.wait_max:
            self.go("down", f"no Find in {self.args.wait_max:.0f} s")
        return roll, pitch

    def start_find(self, now, name):
        self.want = name
        self.args.close_box = self.duck_close_box * CLOSE_SCALE[name]
        self.duck, self.duck_time = None, 0.0
        self.boxes.clear()
        self.searched = self.approached = self.approach_m = 0.0
        self.lost_since = None
        close = f"stops at {100 * self.args.close_box:.0f}% of the picture tall" if self.args.close_box > 0 else "stops on the page's close"
        self.set_task(now, "search", f"find {name}: {close}, searching to the left")


def make_parser():
    p = duck_test.make_parser()
    p.description = "Find mission: rise, hover, wait for Find on the YOLO page, search, face, creep, stop, come down."
    p.add_argument("--wait-max", type=float, default=15.0, help="longest wait for a command while hovering, s")
    p.add_argument("--no-mask", dest="mask_duck", action="store_false", help="flow keeps points on the target")
    # the settings of the best duck runs; --trim 0 0 turns the trim off
    p.set_defaults(trim=[], approach_dist=1.5, approach_max=25.0, mask_duck=True)
    return p


def main():
    base.run(FindTest, base.parse_args(make_parser()))


if __name__ == "__main__":
    main()
