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

`birdie fly` does not arm. After the pilot arms from Mission Control it:
1. streams attitude and thrust;
2. switches to OFFBOARD after 1.2 s;
3. holds 0.5 m with the altitude PID for 8 s (no velocity hold, to see the drift);
4. runs velocity hold for 20 s;
5. lowers thrust to 0.34 until the pilot disarms.

Limits:
- thrust 0.34-0.50;
- tilt at most 0.05 rad (about 3 deg);
- velocity hold levels out for good if the speed stays above 0.6 m/s for 1 s.

Space in Mission Control disarms. Do not stop the script with Ctrl-C in the air: losing setpoints in OFFBOARD
triggers PX4's failsafe.

The altitude gains for birdie (`z_pid_birdie.yaml`, hover thrust K 0.45) are a starting
guess. Hover thrust depends a lot on the battery.
