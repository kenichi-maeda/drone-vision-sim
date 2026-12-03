# Velocity hold

The drone measures its own horizontal velocity with the front camera (optical flow over the
floor, scaled by the bottom ToF height) and tilts against it to stay in place. No GPS or
position estimate is needed, so it is meant for the real DD24-B. The code lives in
`packages/drone_vision/drone_vision/velocity_hold/`:

| File | What it does |
| --- | --- |
| `flow.py` | Camera model, floor geometry, and the flow estimator (velocity in m/s) |
| `control.py` | The PID from the Duckietown altitude LX, and `VelocityHold` (velocity -> roll/pitch) |
| `sim_clock.py` | How fast the sim runs compared to real time, read from PX4's clock (1.0 on the real drone) |
| `flight.py` | The node: `monitor` (measure only) or `fly` |

Gains are in `packages/drone_vision/config/` (`velocity_pid.yaml`, `z_pid.yaml` for the sim,
`z_pid_birdie.yaml` for the real drone, untuned).

## Results in the sim (`flow_sandbox` map)

- Flow matches PX4's velocity within about 0.01-0.03 m/s at low speed, after correcting for
  the sim running at 0.25-0.45x real time.
- After a push of 0.2-0.3 m/s, velocity hold brings the drone to about 0.02-0.04 m/s within
  about 3 s and keeps it within about 5-12 cm.
- The monitor's distance over a 3.2 m flight was within 7% of PX4's.
- Gains are untuned: P-only leaves a slow creep (about 0.03 m/s).

## Running it

The session checklist (laptop page, tunnel, Mission Control, and these
processes) is in [real-drone/README.md](real-drone/README.md).

`flight.py` runs inside the drone's `ros2-mavros` container, which has OpenCV, numpy and
MAVROS. No image build is needed: copy the package in and run it.

```bash
# On the laptop, from the repo root
tar czf dv.tgz -C packages --exclude=__pycache__ --exclude=test drone_vision
scp dv.tgz duckie@<birdie-ip>:/tmp/

# On birdie
docker cp /tmp/dv.tgz ros2-mavros:/tmp/
docker exec -it ros2-mavros bash
mkdir -p /tmp/dv && tar xzf /tmp/dv.tgz -C /tmp/dv && cd /tmp/dv/drone_vision
source /opt/ros/jazzy/setup.bash
python3 -m drone_vision.velocity_hold.flight birdie monitor
```

In the sim, do the same inside `dts-virtual-<robot>` and add `VEHICLE_NAME=<robot>` and
`ROS_DOMAIN_ID=42`, then use `sim` instead of `birdie`.

## Real drone plan

### 1. Handheld test (no flying)

Start `birdie monitor`. It prints once a second: velocity, distance moved since start,
degrees turned, height, frames and how many floor features it tracks. Restart it to zero the
distance. Hold the drone level, camera forward, at about 0.5 m (it needs a height above
0.10 m).

| Move | Expected |
| --- | --- |
| 1 m forward along a tape measure | moved fwd about +1.00, left about 0 |
| 1 m to the left | left about +1.00 |
| Turn 90 deg left in place | turned about +90, moved about 0 |
| Tilt nose down / up and side to side in place | moved stays about 0 |
| Repeat forward at 0.3 m and 0.8 m | about +1.00 each time |

Also check:
- the first lines: camera size, and no calibration warning;
- frames per second (the frame count per line), roughly 15;
- inliers well above 20 over the real floor.

How to read the results:
- A distance off by the same factor every time points to the camera tilt (60 deg assumed) or the calibration.
- Movement while only tilting points to an IMU sign problem.
- Swapped or reversed directions point to the camera axes.

Set `RECORD_DIR=/tmp/rec` to save frames plus a CSV for offline replay, then copy it back with
`docker cp ros2-mavros:/tmp/rec .`.

### 2. Monitor during an existing flight

Run `birdie monitor` while the existing flight script (`scripts/birdie_flight.py` on the
`real-drone` branch) flies. That shows the real drift in the air without our controller
touching anything. It also settles which pitch sign leans forward:
- That script leans with pitch -0.03 for "forward".
- In the sim, positive pitch moves forward (checked against PX4).
- If the drone moves backward when that script leans, the sim convention holds on the real drone too.

### 3. Fly velocity hold (TA, goggles, props clear)

Stop `scripts/birdie_flight.py` first. The two scripts both publish attitude, so they must not run together.

`birdie fly` does not arm. After the pilot arms from Mission Control it:
1. streams attitude and thrust;
2. switches to OFFBOARD after 1.2 s;
3. holds with the same altitude governor, and tilts against the camera velocity;
4. once the height has stayed within 0.06 m of 0.30 m for 1.5 seconds, turns once at 0.45 rad/s until the rubber duck is in frame. A hop that never settles there still turns after 8 seconds above 0.10 m;
5. faces the duck and creeps forward at 0.15 m/s without yawing while it stays centered;
6. when the page reports the duck at the stopping distance (code 3, a box at least 64 px tall) and it is centered, holds still for 1 second so the forward speed is gone, then lowers thrust to 0.34. It also lowers thrust when the full turn finds nothing, or at 120 seconds. A close duck that is off to one side is faced first.

The script does not take off blind. If no camera frame arrived in the second before the arm, it logs "No camera picture. Not taking off. Disarm." and leaves the motors at the idle of the zero stick; that arm stays refused until Space. If the frames stop for 2 seconds in flight, it lowers thrust to 0.34 with the reason "camera picture stopped". On 2026-12-03 a hop flew with a frozen camera driver: the tilt stayed level, the drone drifted, and the full turn found no duck.

On birdie the script appends what it saw and sent to `/tmp/birdie-metrics/hold.jsonl` inside the container: ten lines a second in flight, one a second on the ground (height, raw range, attitude, vertical acceleration, thrust, learned thrust, climb, tilt sent, flow, camera age, flow age, the gap since the last control tick, held height jumps, pack voltage, mission phase, duck code, duck box height and row). A failed write stops the trace and not the flight. `test/test_flight_birdie.py` flies the whole birdie mission on a laptop with stand-ins for ROS: the refused blind arm, the OFFBOARD handoff, the voltage scale, the circle, the lock, the approach, the stop, the descent, a height reading that jumps, and the flow thread. It needs OpenCV, so run it with the dashboard venv: `~/classes/cs1951r/yolo-dashboard/.venv/bin/python packages/drone_vision/test/test_flight_birdie.py`. The same file runs inside `ros2-mavros` on the Pi.

On birdie the flow runs on its own thread, on the picture decoded at half size (240x320). On the control thread, one full-size frame took about 150 ms on the Pi, so the 20 Hz loop ran at 5.4 Hz, the height arrived 6 times a second and the IMU 5 times. Measured on the Pi on 2026-12-03 with the new arrangement: 19.6 Hz, height 30 times a second, IMU 48, and a flow frame takes about 25 ms. `BIRDIE_FLOW_THREAD=0` puts the flow back on the control thread. The sim and `monitor` still use the full picture on the control thread.

The duck lock comes from the 8091 page on `/drone_vision/yolo_detection`. A sample older than 0.8 seconds is ignored. While the camera flow is missing, the tilt stays level for that sample and the velocity integral is kept. Only the altitude PID runs. After Space, the script stays running, returns to STABILIZED, and waits for another arm. It does not do that while the heartbeat status is 8.

Limits:
- thrust 0.34-0.56 after the pack-voltage scale; the altitude law itself stays between 0.42 and 0.53;
- with no height reading, thrust stays at 50 percent, which is the thrust that lifted on birdie;
- tilt at most 0.05 rad (about 3 deg);
- velocity Ki is 0.03, so a steady creep builds a holding tilt and stops about 0.3 m from liftoff;
- velocity hold levels out for good if the speed stays above 0.6 m/s for 1 s, except while a yaw rate is being commanded;
- a height reading that steps further than 0.05 m plus 1.0 m/s times the sample gap is held back. The last height is kept for up to 0.5 s. If the new reading is still there, it becomes the height, and the step is not read as a climb.

Space in Mission Control disarms. Do not stop the script with Ctrl-C in the air: losing setpoints in OFFBOARD
triggers PX4's failsafe.

The altitude gains for birdie are in `z_pid_birdie.yaml`. K is 0.50 and Kp is 0.06. The hold aims at 0.30 m. Thrust stays between 42 and 53 percent at every height, and takeoff is 50 percent. That command is then multiplied by 14.7 V over the pack voltage from `/mavros/sys_status` (filtered over 0.5 s, kept between 0.90 and 1.12), and the result never passes 56 percent. The number comes from four hops on 2026-12-03, read as thrust times pack voltage: about 7.2 held 0.30 m, 7.0 sank to 0.12 m (50 percent on a pack that had sagged to 14.0 V), and 7.45 to 7.55 shot up to 0.75 m (50 percent at 15.0 V). With 14.7 V as the reference, 50 percent from the law is always 7.35. A full pack gets about 46 to 48 percent at takeoff and a sagging one gets up to 56. Each flight line logs the pack voltage and the scale. In both duck hops of 2026-12-03 the law sat at that 50 percent for six samples in ten and the drone still hung at 0.17 to 0.20 m, held up by the ground cushion, so 7.35 is a little short of a free hover on that pack. The learned thrust may now rise to 52 percent while the drone hangs below 0.30 m, and the brake and the proportional term may reach 53. It learns only while the drone is not already moving toward 0.30 m, so a slow takeoff climb does not wind it up. The brake is 0.08 on a climb and on a fall, on a climb rate smoothed over 0.15 s and capped at 0.6 m/s, and the command slews at 1.0 per second. A missing height holds the learned thrust and creeps a low one back toward 50 percent only while the reading stays gone. The learned thrust walks down toward 0.44 while a calm hover is above 0.30 m. 34 percent is only the descent. `test_control.py` flies the law on a small vertical model with a ground cushion: hover needs from 4 percent under to 4 percent over the takeoff thrust all settle at 0.30 m, at 20 Hz and at 5.5 Hz. The model is not the drone. A lock stops the search, and a later miss does not start another turn. While the duck is centered, the approach creeps forward without yawing.
