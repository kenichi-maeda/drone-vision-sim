# Start the real drone (birdie)

This is the session checklist for the physical Duckiedrone. The aircraft is
`birdie`, a DD24-B. The simulator robot is `birdie123test` and uses a
different program. Do not start `safe_hover.py` on birdie.

Read [what-we-know.md](what-we-know.md) before you change code or fly. It is
the state of this aircraft at the end of 2026-12-03: the two duck hops, the
control changes that have not flown, and why the camera went silent.
What each file does is in [files.md](files.md). Earlier flights, trim, and
the saved PX4 parameters are in [../real_drone.md](../real_drone.md). The
velocity hold itself is in [../velocity_hold.md](../velocity_hold.md).
To fly to an object picked on the YOLO page, see [find-mission.md](find-mission.md).

Official bring-up, if the robot has never been set up, is the
[Duckiedrone operation manual (ente)](https://docs.duckietown.com/ente/opmanual-dd24/intro.html).
This page is what to start on a robot that is already on the `ente` image.

## Containers on your laptop

`dts` and the simulator need Docker. The flight script does not run in Docker
on your laptop. It runs on the Pi, inside the `ros2-mavros` container that
Duckietown already started.

- **Mac:** install [OrbStack](https://orbstack.dev/) and leave it running.
  It provides the `docker` command. Do not also install Docker Desktop.
- **Windows:** install WSL2 with Ubuntu, and Docker Desktop with the WSL2
  backend turned on for that Ubuntu. Clone this repo inside the Linux home
  directory (`~/...`), not under `/mnt/c`. Run every command on this page
  from the Ubuntu terminal. PowerShell is the wrong shell for these scripts.
- **Linux:** Docker Engine, and your user in the `docker` group.

Check with `docker info`. It has to print a server version before `dts` will
work. Never run `sudo dts`.

Install the Duckietown shell for the `ente` distribution from the operation
manual, and use that `dts`. On a course machine it may already be
`~/classes/cs1951r/dts/bin/dts`.

## Once, on your laptop

```bash
git clone https://github.com/kenichi-maeda/drone-vision-sim.git
cd drone-vision-sim
git checkout real-drone
```

The flight page is `yolo-dashboard/server.py`. It needs Python 3.12, OpenCV,
NumPy, PyTorch, Ultralytics, and `websocket-client`:

```bash
python3 -m venv ~/birdie-vision
~/birdie-vision/bin/pip install opencv-python numpy torch ultralytics websocket-client
```

The page loads `yolo-dashboard/yoloe-11s-seg.pt`. That weight is not in git.
Download the Ultralytics YOLOE checkpoint of that name and put it beside
`server.py`. Do not commit it.

## Every session

A flight needs a TA, goggles, and the props clear. The script does not arm.
The pilot arms from Mission Control, and the motors spin as soon as it is
armed. Space on that page disarms, including in the air.

### 1. Find the drone

The address moves with DHCP. `birdie.local` does not resolve on RLAB. If your
laptop's hosts file maps `birdie.local` to `127.0.0.1`, that name is your
laptop, not the drone. On 2026-12-03 the drone answered at `128.148.140.50`.
Confirm before copying anything:

```bash
dts fleet discover --type duckiedrone
ssh duckie@ROBOT_IP hostname
```

SSH user is `duckie`. The password is `birdie12`. `hostname` must print `birdie`.

### 2. Duckietown stack on the Pi

The camera, MAVROS, rosbridge, altitude, and time-of-flight containers are
started by Docker on the Pi and come back after a reboot. If `docker ps` on
the Pi shows them missing:

```bash
dts stack up -H ROBOT_IP -d duckietown/duckiedrone
```

Add `--pull` only when you mean to update images. A pull downloads hundreds
of megabytes on the Pi and can take it off the network until it finishes.

Leave `driver-tof-top` and `ros2-tof-top` stopped. No top sensor is fitted.
Their restart policy is `unless-stopped`, so they stay stopped across a reboot.

`scripts/birdie_guard.sh` runs on the Pi host from duckie's crontab, at
`~/birdie-guard/guard.sh`. It clears a simulator hookup that would silence
the camera and the height sensor, and it restarts a frozen camera driver.
After a `dts` update that recreates `driver-camera`, put the stream watchdog
back. The commands are in
[../real_drone.md](../real_drone.md) under "Stream watchdog inside the driver".

### 3. Tunnel and Mission Control

The flight page reads the camera from `ws://127.0.0.1:9001`, so rosbridge has
to be forwarded to your laptop. Leave this SSH session open:

```bash
ssh -N \
  -o ServerAliveInterval=5 -o ServerAliveCountMax=3 \
  -L 127.0.0.1:9001:127.0.0.1:9001 \
  duckie@ROBOT_IP
```

In Chrome, open Mission Control and leave that tab in the foreground. The
flight controller's status stays at 0 until that page is publishing the
joystick:

```text
http://ROBOT_IP/dashboard/robot/mission_control/
```

Space on that page disarms. Do not press KILL unless you need an immediate
stop. KILL force-disarms and can latch a lockdown.

### 4. Flight page

In a second terminal:

```bash
cd drone-vision-sim/yolo-dashboard
~/birdie-vision/bin/python server.py
```

Open `http://127.0.0.1:8091/`. The picture should be moving, and the line
should read disarmed, `STABILIZED`, status 3, a pack voltage, and a height.
`/status` reports the same thing:

```bash
curl -s http://127.0.0.1:8091/status
```

Do not also run `scripts/real_camera.py` (port 8093) or a second copy of
`server.py`. Extra camera subscribers on rosbridge drop this page to a few
frames a second.

The page publishes the duck lock on `/drone_vision/yolo_detection`. The
flight script ignores a sample older than 0.8 s.

### 5. Flight script and recorder

These two run inside `ros2-mavros` on the Pi. Copy them when the files
changed, or when `/tmp/dv` is missing after a container was recreated.
`/tmp` inside the container has survived a reboot, but the processes have not.

From the repo root, on your laptop:

```bash
tar czf /tmp/dv.tgz -C packages --exclude=__pycache__ --exclude=test drone_vision
scp /tmp/dv.tgz scripts/record_metrics.py duckie@ROBOT_IP:/tmp/
ssh duckie@ROBOT_IP 'docker cp /tmp/dv.tgz ros2-mavros:/tmp/ && docker cp /tmp/record_metrics.py ros2-mavros:/tmp/record_metrics.py && docker exec ros2-mavros bash -lc "mkdir -p /tmp/dv && tar xzf /tmp/dv.tgz -C /tmp/dv"'
```

Stop an old copy before starting another. Both publish attitude, and so does
`scripts/birdie_flight.py`. On the ground only: in `docker exec ros2-mavros
ps -eo pid,ppid,args`, find `python3 -u -m drone_vision.velocity_hold.flight`
and `python3 -u /tmp/record_metrics.py`, and kill each Python pid and its
bash parent. Do not use `pkill -f velocity_hold`. Do not stop the script in
the air. Losing setpoints in OFFBOARD trips the PX4 failsafe.

Start one of each:

```bash
ssh duckie@ROBOT_IP 'docker exec -d ros2-mavros bash -lc "source /opt/ros/jazzy/setup.bash && mkdir -p /tmp/birdie-metrics && python3 -u /tmp/record_metrics.py >>/tmp/birdie-metrics/recorder.out 2>&1"'
ssh duckie@ROBOT_IP 'docker exec -d ros2-mavros bash -lc "source /opt/ros/jazzy/setup.bash && cd /tmp/dv/drone_vision && VEHICLE_NAME=birdie python3 -u -m drone_vision.velocity_hold.flight birdie fly >/tmp/velocity-hold.log 2>&1"'
```

The log should contain `thrust_scaling set to 1`, `camera 240x320 for flow`,
and `flow runs on its own thread`. MAVROS starts with `thrust_scaling` unset,
and then it drops every attitude message, so the mode stays `STABILIZED` and
the props stay at idle. The script sets that parameter to 1 as it starts.

```bash
ssh duckie@ROBOT_IP 'docker exec ros2-mavros sh -c "tr -d \"\\000\" < /tmp/velocity-hold.log | tail -n 20"'
```

## Ready to arm

All of these, at the same time:

- Disarmed, mode `STABILIZED`, heartbeat status 3. Status 0 means Mission
  Control is not publishing. Status 8 means the flight controller is locked.
  Do not arm on 0 or 8. For status 8, reboot the flight controller with
  MAVLink command 246, set `STABILIZED`, and confirm status 3.
- `http://127.0.0.1:8091/` shows a live picture, not CAMERA STOPPED, and
  `/status` has `"ready": true`.
- Exactly one `velocity_hold.flight birdie fly`, and no `birdie_flight.py`
  and no `safe_hover.py`.
- The log says `thrust_scaling set to 1`.
- The height line is a number, not `--`. On the floor the filtered height
  stays empty until the drone is above about 0.05 m. The raw range near
  0.02 m is the sensor seeing the floor.

The pilot arms from Mission Control. The script then holds about 0.30 m,
turns until the rubber duck is in frame, faces it, creeps in, stops for one
second when the page reports the duck close (a box at least 64 px tall), and
lands. It refuses the arm if no camera frame arrived in the previous second,
and it lands if the frames stop for 2 seconds in flight.

## If the picture is down

Read `~/birdie-guard/guard.log` on the Pi, then the camera section of
[what-we-know.md](what-we-know.md). The three failures look alike on the
page and are not the same fault. A line `raw capture N: 0 receiver
interrupts` that repeats means the sensor is not sending pixels. That is
the state the camera was left in at 18:25 UTC on 2026-12-03, including
after a battery pull. Unplug the battery, reseat the camera ribbon at the
Pi and at the camera, and power on.
Do not unload `bcm2835_unicam_legacy` or `ov5647`. That unload has hung the
kernel. Carrying the drone has frozen the driver; wait until the page says
READY before arming.

## Logs

| Where | File | What |
| --- | --- | --- |
| `ros2-mavros` | `/tmp/velocity-hold.log` | Flight script text |
| `ros2-mavros` | `/tmp/birdie-metrics/hold.jsonl` | What the script saw and sent, 10 Hz in flight |
| `ros2-mavros` | `/tmp/birdie-metrics/flight.jsonl` | What the flight controller reported |
| Pi host | `~/birdie-guard/guard.log` | Camera and simulator-hookup recoveries |
| Laptop | the `server.py` terminal | Page errors |

## Do not

- Arm from a script, or from this laptop.
- Run `safe_hover.py`, or run `scripts/birdie_flight.py` at the same time as
  velocity hold.
- Run `sudo dts`.
- Change the saved board trim (`SENS_BOARD_Y_OFF` 1.66, `SENS_BOARD_X_OFF`
  -0.25) or set `COM_RC_IN_MODE` to 4. The saved parameters and why they
  stay there are in [../real_drone.md](../real_drone.md).
- Stop the flight script with Ctrl-C while it is in OFFBOARD.
