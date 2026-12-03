# Real-drone files

What to start is in [README.md](README.md). This page is what the files on
the `real-drone` branch do for the physical aircraft. The simulator still
uses `safe_hover.py`, the workbench, and port 8090. Those are not this flight.

## What runs where

| Where | Process | From | When |
| --- | --- | --- | --- |
| Laptop | `yolo-dashboard/server.py` on port 8091 | this repo | every session |
| Laptop | SSH forward of rosbridge port 9001 | — | every session, left open |
| Laptop browser | Mission Control | the Pi dashboard | every session, tab in front |
| Pi, from crontab | `~/birdie-guard/guard.sh` | `scripts/birdie_guard.sh` | boot |
| Pi container `driver-camera` | stream watchdog inside picamera2 | `scripts/picamera2_null_preview.py` | already installed; lost if the container is recreated |
| Pi container `ros2-mavros` | `record_metrics.py` | `scripts/record_metrics.py` | every session |
| Pi container `ros2-mavros` | `python3 -m drone_vision.velocity_hold.flight birdie fly` | `packages/drone_vision/` | every session |

Duckietown starts the rest: `driver-camera`, `ros2-camera`, `ros2-mavros`,
`ros2-rosbridge-websocket`, `altitude`, and the bottom, left, and right
time-of-flight containers. `driver-tof-top` and `ros2-tof-top` stay stopped.

## Laptop page

`yolo-dashboard/server.py` is the flight page at `http://127.0.0.1:8091/`.

It subscribes to `/birdie/camera_node/image/compressed` through rosbridge at
`ws://127.0.0.1:9001`, using `cbor-raw` so the bridge does not turn every
frame into text. It draws the rubber-duck lock, publishes that lock as
`std_msgs/Float32MultiArray` on `/drone_vision/yolo_detection`, and shows
armed state, mode, heartbeat status, pack voltage, and height.

The duck is in range at a box of at least 48 px (`DUCK_MIN_H`) and close at
64 px (`DUCK_STOP_H`). Close is range code 3. The flight script faces the
duck, holds still for one second, and lands. The weight
`yoloe-11s-seg.pt` sits beside this file and is not in git. YOLOv8n does not
name the rubber duck, which is why this page uses YOLOE.

`/status` is the readiness JSON. `/frame.jpg` is the latest picture.

## Flight package

Copied into the Pi at `/tmp/dv/drone_vision` and run from there. Nothing
here is installed into the image.

| File | Role |
| --- | --- |
| `packages/drone_vision/drone_vision/velocity_hold/flight.py` | ROS node. `birdie monitor` measures and commands nothing. `birdie fly` waits for the pilot to arm, then holds, searches, approaches, and lands. It never arms or disarms. On birdie it decodes the flow picture at half size on its own thread, so the 20 Hz loop is not stuck behind a 150 ms frame. |
| `packages/drone_vision/drone_vision/velocity_hold/control.py` | `BirdieAltitude` holds 0.30 m between 42 and 53 percent thrust and scales that by pack voltage, never past 56 percent. `VelocityHold` tilts against the camera velocity, at most 0.05 rad. `DuckMission` is the one circle, the lock, the 0.15 m/s approach, the one-second stop, and the descent. `VoltageScale` is the 14.7 V pack reference. |
| `packages/drone_vision/drone_vision/velocity_hold/flow.py` | Camera model, floor geometry, and optical flow in m/s. `FlowConfig.for_reduced` is the half-size setting used on birdie. |
| `packages/drone_vision/drone_vision/velocity_hold/sim_clock.py` | How fast the simulator is running, from the PX4 clock. It stays 1.0 on the real drone. |
| `packages/drone_vision/config/z_pid_birdie.yaml` | Altitude feedforward `K` 0.50 and `Kp` 0.06 for birdie. `Kd` is not applied. |
| `packages/drone_vision/config/velocity_pid.yaml` | Velocity tilt gains. `Kp` 0.15, `Ki` 0.03, `Kd` 0. |
| `packages/drone_vision/config/z_pid.yaml` | Altitude gains for the simulator only. |

`flight.py` writes `/tmp/birdie-metrics/hold.jsonl` inside `ros2-mavros`:
ten lines a second in flight and one a second on the ground. A failed write
stops the trace and not the flight. The row includes height, raw range,
attitude, vertical acceleration, thrust, learned thrust, climb, the tilt
sent, flow, camera age, flow age, the control-loop gap, held height jumps,
pack voltage, mission phase, duck code, and the duck box.

## Scripts

| File | Role |
| --- | --- |
| `scripts/record_metrics.py` | Read-only recorder inside `ros2-mavros`. It publishes nothing and does not subscribe to the camera. It appends `/tmp/birdie-metrics/flight.jsonl`: the thrust PX4 accepted, motor outputs, pack, mode, PX4 text, and the left and right ranges. Height and the duck lock are in `hold.jsonl`, not here. |
| `scripts/birdie_guard.sh` | Installed on the Pi as `~/birdie-guard/guard.sh` and started from crontab. Once a second it clears `hil/connection` on port 11411, which is what makes the camera and the height drivers drop their real readings when a Duckiematrix attaches. Every 5 s it restarts a camera driver that has stopped using CPU. The log is `~/birdie-guard/guard.log`. |
| `scripts/picamera2_null_preview.py` | picamera2's `previews/null_preview.py` plus a watchdog in the camera event loop. Installed inside `driver-camera`. If the stream is up and no frame arrives for 1 s, it restarts the stream in place, at most twice, without restarting the container. Lost when that container is recreated. |
| `scripts/birdie_flight.py` | The earlier physical flight script. It also publishes attitude. Do not run it while velocity hold is running. |
| `scripts/real_camera.py` | An earlier laptop camera page on port 8093. It only reads pictures, and its bridge address is a stale DHCP address. Leave it stopped during a flight. |

## Tests

Run on a laptop. They do not talk to the drone.

| File | Covers |
| --- | --- |
| `packages/drone_vision/test/test_flight_birdie.py` | The birdie mission against stand-ins for ROS: refused blind arm, OFFBOARD handoff, voltage scale, circle, lock, approach, stop, descent, a height jump, and the flow thread. Needs OpenCV. |
| `packages/drone_vision/test/test_control.py` | Altitude law, velocity hold, and the duck mission, including a small vertical model with a ground cushion. |
| `packages/drone_vision/test/test_flow.py` | Flow on a full picture and on the half-size picture. |
| `packages/drone_vision/test/test_camera_watchdog.py` | The stream watchdog against a stand-in camera. |

`test_flight_birdie.py` is the one to run before copying a flight-script
change to the Pi:

```bash
~/birdie-vision/bin/python packages/drone_vision/test/test_flight_birdie.py
```

## Docs

| File | Role |
| --- | --- |
| `docs/real-drone/README.md` | What to start. |
| `docs/real-drone/what-we-know.md` | The state of birdie at the end of 2026-12-03: both duck hops, the unflown changes, and the camera fault. |
| `docs/real-drone/files.md` | This page. |
| `docs/real_drone.md` | Aircraft, saved PX4 parameters, trim, sensor failures, and the flights that set the current limits. |
| `docs/velocity_hold.md` | How velocity hold measures speed, the handheld carry test, and the gains. |

## Not in git

- `yolo-dashboard/yoloe-11s-seg.pt`, the page's detector weight.
- The duckie SSH password.
- `/tmp` on the Pi: the copied package, the logs, and `hold.jsonl`. Copy the
  package again after a container is recreated.
- `~/birdie-guard/` on the Pi. It is a copy of `scripts/birdie_guard.sh`,
  plus the guard log and the stall dumps.

## Simulator files that must stay off birdie

| File | Why it stays off the real drone |
| --- | --- |
| `packages/drone_vision/drone_vision/safe_hover.py` | Arms, calls `AUTO.TAKEOFF`, and flies position setpoints. This airframe has no position estimate PX4 can follow. |
| `scripts/view_camera.py` | Forwards the simulator camera page to port 8090. |
| `packages/drone_vision/drone_vision/yolo_detector.py` | Simulator detector node. The real duck lock comes from `yolo-dashboard/server.py`. |
| `packages/drone_vision/drone_vision/yolo_infer.py` | ROS-free YOLOv8n pass used by `scripts/real_camera.py`. |
| `packages/drone_vision/config/z_pid.yaml` | Simulator altitude gains. Birdie reads `z_pid_birdie.yaml`. |
