# Find mission on birdie

`find_test` flies birdie to an object you choose on the YOLO page:

1. It rises to 0.25 m and hovers.
2. It waits up to 15 s for you to press **Find** on the page.
3. It turns left until the object is in view and faces it.
4. It creeps toward the object.
5. It stops, then lands on its own.

The objects it can find are `rubber duck`, `ball` and `water bottle`.

The script never arms. The pilot arms from Mission Control. A flight needs a TA, goggles and the props clear.

Setting up the laptop (venv, YOLOE weight) and the Pi stack is in [README.md](README.md). This page assumes that is done.

## Every session

Run these from the repo root on your laptop, on branch `control/flight-tests`. Replace `ROBOT_IP` with the drone's address (`ping birdie.local`, or `dts fleet discover --type duckiedrone`). The ssh password is `birdie12`.

**1. Tunnel the drone's rosbridge.** Leave this terminal open.

```bash
ssh -N -o ServerAliveInterval=5 -o ServerAliveCountMax=3 -L 127.0.0.1:9001:127.0.0.1:9001 duckie@ROBOT_IP
```

**2. Start the YOLO page.** Leave this terminal open too.

```bash
cd yolo-dashboard && CAMERA_THROTTLE_MS=100 ~/birdie-vision/bin/python server.py
```

Open `http://127.0.0.1:8091/`. The picture should move, and the page should say "No object selected". Run only one copy of the page.

**3. Open Mission Control** in Chrome and keep that tab in front:

```text
http://ROBOT_IP/dashboard/robot/mission_control/
```

**4. Copy the code to the drone.** Copy again whenever the code changes or the container was recreated.

```bash
tar czf /tmp/dv.tgz -C packages --exclude=__pycache__ --exclude=test drone_vision
scp /tmp/dv.tgz duckie@ROBOT_IP:/tmp/
ssh duckie@ROBOT_IP 'docker cp /tmp/dv.tgz ros2-mavros:/tmp/ && docker exec ros2-mavros bash -c "rm -rf /tmp/dv && mkdir /tmp/dv && tar xzf /tmp/dv.tgz -C /tmp/dv"'
```

## Fly

Make sure nothing else is flying: no `velocity_hold.flight`, no `birdie_flight.py`, no `safe_hover.py`. Then start the script. It runs in the foreground, so keep this terminal visible.

```bash
ssh -t duckie@ROBOT_IP 'docker exec -it ros2-mavros bash -lc "source /opt/ros/jazzy/setup.bash && cd /tmp/dv/drone_vision && python3 -u -m drone_vision.velocity_hold.find_test"'
```

1. The pilot arms from Mission Control. The drone climbs and hovers.
2. When the terminal prints `hovering, waiting for Find on the YOLO page`, type the object on the page and press **Find**. Find only counts once the drone is hovering. If you pressed it earlier, press it again.
3. The terminal prints what it is doing, e.g. `find water bottle: stops at 40% of the picture tall, searching to the left`.
4. If no Find arrives within 15 s, the drone lands.

**To stop early:**
- Ctrl-C once in the script's terminal starts the slow landing. A second Ctrl-C quits the script, but only do that on the ground.
- Space in Mission Control disarms, even in the air.

## How it decides where to stop

The page sends the drone only the box of the object you asked for. Other objects are boxed on the page but are never sent.

The drone stops at whichever of these comes first:
- the object's box reaches a set share of the picture height;
- it has crept 1.5 m, measured by the camera's floor flow;
- 25 s of creeping.

The stop size depends on the object, because taller objects fill the picture from farther away. The values are set in `CLOSE_SCALE` in [find_test.py](../../packages/drone_vision/drone_vision/velocity_hold/find_test.py):

| Object | Stops when the box is this tall |
| --- | --- |
| ball | 14% of the picture |
| rubber duck | 18% |
| water bottle | 40% |

If it stops too early or too late for one object, change that object's number in `CLOSE_SCALE`.

## Defaults and flags

With no flags it uses the settings from the best duck runs:
- the measured trim;
- `--approach-dist 1.5`;
- `--approach-max 25`;
- the target's box masked out of the floor flow.

Useful overrides:

| Flag | Effect |
| --- | --- |
| `--wait-max 20` | wait longer for Find, in s |
| `--approach-dist 1.0` | creep a shorter distance, in m |
| `--close-box 0.2` | the duck's stop size; the other objects scale from it |
| `--no-mask` | keep the flow points on the target |
| `--trim 0 0` | no trim |

`python3 -m drone_vision.velocity_hold.find_test --help` lists the rest.

## Logs

Each run writes CSV files to `/tmp/alt-test/` inside `ros2-mavros`: `alt-*` (height and thrust), `hold-*` (flow and tilt) and `duck-*` (mission tasks and target boxes). To copy them to your laptop:

```bash
ssh duckie@ROBOT_IP 'docker cp ros2-mavros:/tmp/alt-test/. /tmp/alt-test/'
mkdir -p ~/alt-test && scp 'duckie@ROBOT_IP:/tmp/alt-test/*.csv' ~/alt-test/
```

## If something is wrong

- **The page has no picture after a drone reboot:** the tunnel died with the reboot. Restart step 1.
- **Find does nothing:**
  - the drone wasn't hovering yet, so press Find again;
  - or the name isn't one of the three objects.
- **The old `duck_test` gets no duck:** the page starts with no object selected. Press Find with `rubber duck` once before running it.

## Tests

`packages/drone_vision/test/test_find_test.py` flies the mission against a Python model of birdie, with fake page commands. It needs no drone or simulator. To run the whole test suite:

```bash
cd packages/drone_vision && PYTHONPATH=. python -m pytest -q test
```

Use a Python with numpy, OpenCV, pytest and pyyaml.
