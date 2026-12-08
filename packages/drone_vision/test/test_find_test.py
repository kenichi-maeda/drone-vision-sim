"""Find mission against the birdie model: commands from a fake YOLO page, a fake duck detector."""

import fake_ros

fake_ros.install()
from drone_vision.velocity_hold.find_test import FindTest  # noqa: E402

TRIM = (0.012, -0.008)


def fly(tmp_path, commands=(), duck_xy=(0.0, 1.0), argv=(), seconds=90, **detector):
    """commands: (time s, text) the page sends; it repeats its newest command, like the real page."""
    cam = fake_ros.flow_camera()
    duck = fake_ros.duck_detector(duck_xy, **detector)
    seen = []

    def feed(drone, t):
        cam(drone, t)
        duck(drone, t)
        sent = [text for at, text in commands if at <= t]
        if sent:
            drone.node.on_command(fake_ros.Fields(data=sent[-1]))
        seen.append(drone.node.task)

    d = fake_ros.Drone(FindTest, argv, tmp_path, trim=TRIM)
    d.run(camera=feed, seconds=seconds)
    d.tasks = [t for i, t in enumerate(seen) if i == 0 or seen[i - 1] != t]
    return d


def test_waits_then_comes_down_without_a_command(tmp_path):
    d = fly(tmp_path, argv=["--wait-max", "5"])
    assert d.tasks[:2] == ["settle", "wait"]
    assert "search" not in d.tasks
    assert d.logged("no Find in 5 s") and d.phases[-1] == "done"


def test_find_the_duck(tmp_path):
    d = fly(tmp_path, commands=[(12.0, "101 find rubber duck")], duck_xy=(0.0, 1.2))
    assert d.tasks[:7] == ["settle", "wait", "search", "center", "steady", "approach", "stop"]
    assert d.logged("find rubber duck") and d.phases[-1] == "done"


def test_another_object_ignores_the_duck(tmp_path):
    d = fly(tmp_path, commands=[(12.0, "102 find ball")], duck_xy=(0.0, 1.2), argv=["--yaw-rate", "0.5"])
    assert "center" not in d.tasks                     # the duck is in view, but it isn't a ball
    assert d.logged("full circle")


def test_close_box_follows_the_object(tmp_path):
    d = fly(tmp_path, commands=[(12.0, "103 find water bottle")], argv=["--wait-max", "5"], seconds=20)
    assert d.node.args.close_box == 0.18 * 2.2 and d.logged("stops at 40% of the picture tall")
    d = fly(tmp_path, commands=[(12.0, "104 find ball")], argv=["--wait-max", "5"], seconds=20)
    assert abs(d.node.args.close_box - 0.18 * 0.8) < 1e-9


def test_command_from_before_the_flight_is_ignored(tmp_path):
    d = fly(tmp_path, commands=[(0.5, "100 find rubber duck")], argv=["--wait-max", "5"])
    assert "search" not in d.tasks and d.logged("ignored: not hovering yet")
    assert d.logged("no Find in 5 s")

