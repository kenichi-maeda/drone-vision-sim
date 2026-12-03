# What we know about birdie

Written at the end of 2026-12-03, from the flights and the camera fault that
day. Read this before changing the flight code or arming. How to start a
session is [README.md](README.md). What each file does is [files.md](files.md).
Trim history, the saved PX4 parameters, and the earlier hops are in
[../real_drone.md](../real_drone.md). The gains and the handheld flow check
are in [../velocity_hold.md](../velocity_hold.md).

Nothing in the "Changed after the two duck hops" section has flown. The
camera was still silent when this was written.

## The aircraft

`birdie` is a Duckietown DD24-B on the `ente` image. The simulator robot
`birdie123test` is a different aircraft and a different controller. The
branch for the physical drone is `real-drone`.

- Companion: Raspberry Pi 4, four cores, ROS 2 Jazzy, MAVROS in
  `duckietown/dt-ros2-interface:ente-arm64v8`. Official commands are `dts`
  as a normal user. `sudo dts` is the wrong command.
- The address moves with DHCP. On this day it was `128.148.140.50`.
  `birdie.local` does not resolve on RLAB. A laptop hosts file that maps
  `birdie.local` to `127.0.0.1` points at that laptop.
- SSH user is `duckie`. The password is the one from the SD-card setup. It
  is not in this repository. `hostname` over SSH must print `birdie`.
- Flight controller: Diatone Mamba F405 MK2 on USB `/dev/ttyACM0`. PX4 tag
  `dd24-mamba-f405-mk2-v1.15.4-1`. The board has no barometer, no
  magnetometer, no GPS, and no current sensor. PX4 has no local position
  and no local altitude. There is no flight-controller log. Voltage is the
  only battery measurement. A 4S pack is empty near 14.0 V.
  `CBRK_SUPPLY_CHK` stays `894281` because the board cannot measure the 5 V
  supply. At 0 the vehicle refuses to arm.
- Do not open the serial port while MAVROS holds it.
- Height in the flight script is the bottom VL53L1X
  (`/birdie/altitude_node/altitude`, chip `0x29` on `/dev/i2c-23`), not a
  PX4 altitude. On the floor the raw range is about 0.018 m and the altitude
  node publishes 0, because its minimum is 0.04 m. The script ignores
  readings under 0.05 m, so a height appears only after liftoff.
- The cage ceiling is about 2.0 to 2.1 m.
- Mission Control is
  `http://ROBOT_IP/dashboard/robot/mission_control/`. Use Chrome. Leave the
  tab in the foreground. Space disarms, including in the air. The on-screen
  throttle is not what this script flies. The KILL button is MAVLink command
  400 with param2 `21196`. That force-disarms and can latch a lockdown. It
  is not command 185. Do not send command 185.
- Motors spin as soon as the vehicle is armed. A flight needs a TA, goggles,
  and the props clear. The script does not arm and does not disarm.

## What has to be running

| Where | What | Survives a reboot? |
| --- | --- | --- |
| Pi, Docker | `driver-camera`, `ros2-camera`, `ros2-mavros`, `ros2-rosbridge-websocket`, `altitude`, bottom and side time-of-flight | yes, restart policy |
| Pi host, crontab | `~/birdie-guard/guard.sh` | yes |
| `driver-camera` | the picamera2 stream watchdog | yes, until that container is recreated by a `dts` update |
| Laptop | SSH forward of port 9001 | no |
| Laptop | `yolo-dashboard/server.py` on port 8091 | no |
| Browser | Mission Control | no. Status stays 0 until this tab is publishing the joystick |
| `ros2-mavros` | `record_metrics.py` and `velocity_hold.flight birdie fly` | the files in `/tmp` survived the 18:20 power cycle; the processes did not |

`driver-tof-top` and `ros2-tof-top` stay stopped. No top sensor is fitted.
`unless-stopped` means a container you stop stays stopped across a reboot
until `docker start`.

Ready to arm, all at once: disarmed, `STABILIZED`, heartbeat status 3, a
pack voltage, the 8091 page showing a live picture and `"ready": true`,
exactly one `velocity_hold.flight birdie fly` and no `birdie_flight.py` and
no `safe_hover.py`, and the flight log containing `thrust_scaling set to 1`.
Status 0 means Mission Control is not publishing. Status 8 means the
controller is locked. Do not arm on 0 or 8. After a status 8, reboot the
flight controller with command 246, set `STABILIZED`, and see status 3
before anyone arms.

MAVROS starts with `thrust_scaling` unset. An unset scale makes it drop
every attitude message, so the mode stays `STABILIZED` and the props stay
at idle. The value in `px4_config.yaml` does not reach the running node.
The flight script sets the parameter to 1 as it starts.

## How the duck flight is supposed to go

`birdie fly` waits for the pilot to arm from Mission Control. Then:

1. It streams attitude and thrust on `/mavros/setpoint_raw/attitude`
   (type mask 7: body rates ignored, quaternion and thrust used) at 20 Hz.
2. After 1.2 s it asks for `OFFBOARD`. The spool-up is 1.0 s, and a mode
   change during that second has locked the controller before.
3. `BirdieAltitude` holds 0.30 m. `VelocityHold` tilts against the camera
   velocity, at most 0.05 rad (about 3 degrees).
4. Once the height has stayed within 0.06 m of 0.30 m for 1.5 s, it turns
   once at 0.45 rad/s until the rubber duck is in frame. A hop that never
   settles still turns after 8 s above 0.10 m. That 8 s fallback is still
   in the code. It is what started the turn in the second hop while the
   drone was at 0.17 m.
5. A lock is duck code 1, 2, or 3. A lock stops the turn, and a later miss
   does not start another turn. The drone faces the duck. Centered means
   the horizontal error is inside 0.18. A duck on the right turns the nose
   right.
6. While the duck stays centered it creeps forward at 0.15 m/s and does not
   yaw. Velocity `Kp` is 0.15, `Ki` is 0.03, `Kd` is 0. The integral is what
   stops a steady creep, about 0.3 m from liftoff. If the speed stays above
   0.6 m/s for 1 s, the tilt levels out, except while a yaw rate is commanded.
7. Code 3 means the page sees a duck box at least 64 px tall. The drone
   faces it if it is off to one side, holds still for 1 s so the forward
   speed is gone, then lowers thrust to 0.34. It also descends when the
   full turn finds nothing, or at 120 s.
8. A duck sample older than 0.8 s is ignored. While the flow is missing,
   the tilt stays level for that sample and the velocity integral is kept.
   Only the altitude law runs.
9. No camera frame in the second before the arm: the script logs
   "No camera picture. Not taking off. Disarm." and leaves the motors at
   idle. That arm stays refused until Space. Frames missing for 2 s in
   flight: thrust goes to 0.34 with the reason "camera picture stopped".
10. After Space the script stays running, asks for `STABILIZED`, and waits
    for another arm. It does not do that while the heartbeat status is 8.
    Do not stop the script with Ctrl-C in the air. Losing setpoints in
    `OFFBOARD` trips the PX4 failsafe.

The yaw command is the heading captured at arm, plus the turn the script
has commanded since. If the body is more than about 0.5 rad away from that
command, the command rebases onto the IMU once. Following the live IMU yaw
on every tick was tried and removed: every disturbance became the new
setpoint, and a skim walked into the corner. Level comes from the board
trim. There is no constant pitch or roll bias in the quaternion.

Positive pitch in this code is nose down, which is forward. Positive roll
is right side down. Positive yaw rate turns left. Camera axes are x right,
y down, z forward. Body axes are x forward, y left, z up.

## The two duck hops

Both are in `hold.jsonl` and `flight.jsonl` inside `ros2-mavros`, at
17:24:54 and 17:25:53 UTC. Motor PWM is about `109 + 1890 × thrust`. 109 is
the idle of an armed motor. Motors 1 and 2 against 3 and 4 is yaw torque.

### First hop: it flew into the duck

The hover was the best one of the day. Height held 0.31 to 0.33 m. The
drone turned 37 degrees onto the duck and approached for 3.5 s
(17:25:05.4 to 17:25:08.9). The flow read about 0.07 to 0.29 m/s, and the
distance covered was about 0.6 m. The duck code stayed 1 the whole way.

At 17:25:08.9 one motor command fell to 451 and another rose to 1366
(channels 1105, 1366, 1214, 451). The heading moved from 65 degrees to 77
against the command. That is the drone reaching the duck. The code then
went to 4, with the image error at 0.6 to 0.95, which means the duck was
touching the edge of the picture. Disarmed at 17:25:13.9. Afterward the
attitude was roll 21.7 degrees and pitch -15.3 degrees.

The landing rule could not fire. The only "too close" test was a box taller
than 260 px, which is a duck 8 cm from the lens. From 0.3 m up, a duck on
the floor is never nearer than about 0.25 m, so code 3 never came. The box
was about 48 px at the start of that approach. The trace did not record box
size before this change. It does now (`duck_h`, a fraction of the picture,
and `duck_cy`).

Under the good hover the altitude law was already at its old 50 percent
ceiling for most samples. Thrust times pack voltage was 7.35, motors
averaged about 1039 at 14.8 V. There was no extra thrust left. During the
yaw onto the duck the height sank to 0.19–0.20 m.

### Second hop: false climbs, then a drift

Armed at 17:25:53, about a minute after the first hop. The height reading
stepped between about 0.15 m and 0.36 m inside 0.1 to 0.2 s, at least eight
times. One row at 17:25:59.0 went 0.15 to 0.36 m. The drone cannot move
that fast. Each upward step was read as a climb of 1 m/s or more. The brake
took thrust to the 42 percent floor (0.419, motors averaging 902, down from
about 1050) and the drone touched the floor at 17:26:00.5 (0.07–0.08 m).
The same pattern at 17:26:05.5–05.9 (0.35, then 0.17, 0.14, then 0.35;
thrust 0.429; motors averaging 920) put it on the floor again at 17:26:07.1
(0.05 m).

The circle started on the 8 s rule at 17:26:04.8. The height had never
settled. From 17:26:09 to 17:26:11.8 it sat at 0.17–0.18 m with the law
pinned at the 50 percent ceiling. The side sensors read 0.2–0.35 m during
the circle. From 17:26:11.8 the flow was invalid for about six seconds, so
nothing held position. At 17:26:15.8 the motors read 1738, 1999, 270, 109,
which is a hit, with a side sensor at 0.20 m. Disarmed at 17:26:19 with
pitch about +16 degrees.

What made the reading step is not known. The side sensors, the camera, and
the IMU were not recorded finely enough to tell an object or an edge under
the drone from a sensor fault. Look at the floor where that hop flew before
treating the new height gate as the whole fix.

### What was wrong in both

- The control loop ran at about 5.4 Hz, not 20. A trace line came every
  0.19 s, and the camera frame was 0.16 to 0.44 s old at each tick. Full-size
  decode was about 7.5 ms and the flow took 150–167 ms, on the control
  thread. Height samples arrived about 6 times a second and the IMU about
  5 times a second.
- The altitude law was at its 50 percent ceiling for 61 and 65 percent of
  the samples. The drone hung at 0.17–0.20 m on the ground cushion, so 7.35
  (50 percent at the 14.7 V reference) was a little short of a free hover
  on that pack.
- Nothing stopped the approach before the duck.

## What changed after those hops

Deployed to the Pi while disarmed, committed on `real-drone`, and matched
by checksum inside `ros2-mavros` after the 18:20 reboot. None of it has
flown. A newer commit does not update the copy in the container. Copy the
package again after you pull.

- The page reports `close` (code 3) when the duck box is at least 64 px
  tall, including a box cut off by the border when the part that shows is
  that tall. 64 px is about three quarters of the 48 px box that started
  the first approach. It has not been checked with the duck on a table at
  a measured distance. The flight then faces the duck, stops for 1 s, and
  lands.
- The flow on birdie runs on its own thread, on the picture decoded at
  half size (240×320). `BIRDIE_FLOW_THREAD=0` puts it back on the control
  thread. The sim and `monitor` still use the full picture on the control
  thread. Measured on the Pi the same day, disarmed: the loop went from
  5.4 Hz (gap median 186 ms, 90th percentile 258, max 434) to 19.6 Hz
  (median 50 ms, 90th 68, max 113). Height samples went from 6 Hz to 30 Hz.
  The IMU went from 5 samples a second to 48. Camera age at the control
  tick was median 23 ms, 90th percentile 49. A flow frame took median 24 ms,
  90th 49. Flow itself ran at 9.8 frames a second. OpenCV is limited to one
  thread. Four threads were no faster on this Pi.
- A height step larger than 0.05 m plus 1.0 m/s times the sample gap (the
  gap counts at most 0.08 s) is held back. The last height is kept. If the
  new reading is still there after 0.5 s it becomes the height, the
  altitude law is told not to treat the step as a climb (`rebase`), and
  the flow drops its previous frame. A real climb or fall of 1 m/s still
  passes, because each sample then moves about 0.03 m. The first reading
  after a second of silence is taken as it is, so an old height is never
  held across a gap. The rule before this ignored a single jump over
  0.40 m until it repeated three times. The rule before that rejected any
  jump over 0.25 m and never updated, so the log showed the cage ceiling
  while the thrust loop still thought the drone was low.
- The learned thrust may rise to 52 percent while the drone hangs below
  0.30 m, and only while it is not already moving toward 0.30 m, so a slow
  takeoff climb does not wind the learning up. The brake and the
  proportional term may reach 53 percent. The climb rate used by the brake
  is smoothed over 0.15 s and capped at 0.6 m/s. The command still slews
  at 1.0 per second. The first command with no height is 50 percent, not
  the 53 percent ceiling.
- The trace gained `flow_age`, `tick` (seconds since the previous control
  tick), `accel_z`, `jumps` (how many height steps were held back), `k`
  (learned thrust), `climb`, `duck_cy`, and `duck_h`.

A small vertical model in `test_control.py` (ground cushion, motor lag
0.10 s, pack sag) was used to compare the laws. It is not the drone. On
that model the old law hangs at 0.20 m when the hover needs 7.45, which is
1.4 percent above the 7.35 takeoff product, and a false 0.2 m step puts it
on the ground. The new law holds 0.30 m for hover products 7.05 to 7.65, at
20 Hz and at 5.5 Hz, and the peak on the strongest pack stays at or under
0.48 m. The offline tests were 134 passed, and the 12 birdie flight tests
also passed inside `ros2-mavros`.

## The altitude law, in numbers

`BirdieAltitude` in `control.py`. `K` 0.50 and `Kp` 0.06 come from
`config/z_pid_birdie.yaml`. `Ki` and `Kd` from that file are not applied.

| Piece | Value |
| --- | --- |
| Hold height | 0.30 m |
| Takeoff, and the thrust with no height | 0.50 |
| Learned thrust | 0.44 to 0.52. It walks down while a calm hover is above 0.30 m, and up while the drone hangs below and is not already climbing or falling toward the target |
| Law output | 0.42 to 0.53 at every height |
| After the pack scale | never past 0.56. Descent is 0.34 and is outside this law |
| Brake | 0.08 on a climb and on a fall |
| Climb used by the brake | low-passed with a 0.15 s time constant, capped at 0.6 m/s |
| Slew | 1.0 per second, up and down |
| Learning step | 0.08 × height error × dt |
| Missing height | holds the learned thrust. A learned thrust below 0.50 creeps back toward 0.50 at 0.02 per second only while the reading stays gone |

Do not put these back. Each one flew, and each one bounced or failed to lift:

- 34 percent or 36 percent as a hover thrust. 34 percent is only the descent.
- A 47 percent floor below 0.55 m.
- A 54 percent ceiling.
- `Kp` 0.30 or `Kd` 0.25 on the altitude loop.
- A derivative term from the yaml. The 2026-12-01 hops bounced because
  thrust stepped to 36 percent and back to 50.

Read a hover as thrust times pack voltage, not as a thrust percent. Four
hops the same day: a product near 7.2 held 0.30 m, 7.0 sank to 0.12 m
(50 percent on a pack that had sagged to 14.0 V), and 7.45 to 7.55 shot up
to 0.75 m and toward the cage (50 percent at about 15.0 V). The scale is
14.7 V over the pack voltage, filtered over 0.5 s, kept between 0.90 and
1.12. With that reference, 50 percent from the law is always a product of
7.35. A full pack gets about 46 to 48 percent at takeoff. A sagging pack
gets up to 56. Voltages outside 12.0 to 17.2 V are ignored. A missing
reading keeps the last scale, so the thrust does not step. The first
reading starts the filter. Each flight line logs `pack` and `scale`.

The ground cushion is real on this drone. The two duck hops sat at the
50 percent ceiling and still hung at 0.17–0.20 m. Extra thrust that is
right at 0.20 m is too much once the drone is clear of the floor. That is
why the learning stops while the drone is already moving toward 0.30 m,
and why the brake exists.

## Velocity from the camera

The horizontal velocity is optical flow over the floor, scaled by the
bottom height. No GPS and no position estimate.

The flow assumes the camera points 60 degrees below the horizon
(`tilt_deg` in `flight.py`, comment says "DD24-B spec"; where that number
was measured is not known). A still frame on 2026-12-03, drone level on a
table (IMU roll -0.13 degrees, pitch -0.53 degrees), shows the far edge of
the table about 30 degrees above the picture center. With the calibrated
vertical focal length near 311 px, that puts the tilt near 31 to 40
degrees, not 60.

A simulation of "assume 60, truth 35" gave: forward speed read 0.80 to
0.83 of the truth, a 0.3 m/s climb read as +0.085 m/s forward, and the
0.45 rad/s search turn read as 0.08 to 0.11 m/s sideways. Even with the
right tilt, yaw is seen through a lever of about 0.08 m, so a turn is not
a pure zero-velocity measurement. The value was not changed. The check is
the carry test in `velocity_hold.md`: carry the drone one measured metre
at 0.3 m and compare "moved fwd". A distance off by the same factor every
time points at the tilt or the calibration. Movement while only tilting
points at an IMU sign. Swapped directions point at the camera axes.

The on-robot intrinsic file is for a Duckiebot named porsche911, not this
lens. The page straightens the picture with an assumed 110 degree vertical
field, not 160. `rect_fy` used for a rough duck distance is 273.7. The
page's nominal rubber-duck height is 0.08 m. The first hop's 48 px box at
the start of a 0.6 m approach says the real duck paints a larger box than
that nominal, so a meter reading on the page is not a measurement. Use
`duck_h` in the trace, or put the duck on a table.

Flow older than 0.3 s counts as missing. The floor mask is built on the
first camera frame while the drone is still disarmed. Building it on the
first airborne frame blocked the thrust commands after arming, PX4's thrust
fell to 0.08 while the script still computed 0.50, and the drone hit the
floor. That hop peaked at 0.53 m.

## The duck message

The 8091 page publishes `std_msgs/Float32MultiArray` on
`/drone_vision/yolo_detection`.

| Index | Meaning |
| --- | --- |
| 0 | class id |
| 1 | confidence |
| 2 | center x, 0 to 1 |
| 3 | center y, 0 to 1 |
| 4 | horizontal error, positive to the right |
| 5 | vertical error |
| 6 | box width, fraction of the image |
| 7 | box height, fraction of the image |
| 8 | range code: 1 in range, 2 too far, 3 close, 4 touching the edge |

The page subscribes to `/birdie/camera_node/image/compressed` with
`cbor-raw`. The JSON form made rosbridge spend its time turning every
frame into text: the page sat at 10–15 fps and about 370 ms late while the
camera on the Pi was at about 32 fps and 15 ms. With `cbor-raw` the page
shows about 25–30 fps at 50–130 ms. `CAMERA_ENCODING=json` brings the slow
path back. The detector itself updates at about 3.6 fps. Between detector
frames a yellow-and-beak color lock keeps the box. One missed detector
frame holds the last good box for 0.8 s.

In range is a box fully inside the picture and at least 48 px tall. Close
is 64 px (`DUCK_STOP_H`). Too far and touching the edge are not locks.
The doll can be named and is not the flight target. The model is YOLOE
`yoloe-11s-seg.pt` beside `server.py`, prompted with `rubber duck` and
`doll`, confidence 0.25. It is not in git. COCO YOLOX and YOLOv8n called
the doll a teddy bear and missed the duck or called it a traffic light.

A picture older than about 400 ms is discarded without closing the
rosbridge subscription. Closing an idle socket has stopped the camera
driver. A second viewer on 8092 or 8093 drops this page to a few frames a
second. Leave `scripts/real_camera.py` stopped. Its bridge address is a
stale DHCP address from another day.

The page draws armed state, mode, status, voltage, and height across the
top. Ready is disarmed, `STABILIZED`, status 3, with a voltage, a height,
and a picture newer than 1.5 s. A picture older than 2 s is dimmed, with
CAMERA STOPPED across the middle and NO CAMERA on the flight line, and
READY drops. The notice is in the middle because the Mission Control camera
block crops the top and bottom of the tall picture. A notice in the top
band was cut off, and the block looked frozen with no reason.

## The camera: three different failures

These are not the same fault. The guard log says which one you have.

### 1. A Duckiematrix is attached

Port 11411 is open on the lab network. A simulator that attaches writes
`hil/connection`. While that key is set, the camera driver and the
time-of-flight drivers drop their real readings and wait for the
simulator. The driver keeps capturing and never logs "Published the first
image". The height topic stops too. On 2026-12-03 the key pointed at a
Duckiematrix on `mac.rlab.cs.brown.edu` and both the picture and the height
were dead until it was cleared. The guard clears the key every second:

```bash
curl -s http://localhost:11411/data/hil/connection/
curl -s -X POST -H 'Content-Type: application/json' --data null \
  http://localhost:11411/data/hil/connection/
```

Run that on the Pi. Clearing it from a laptop does nothing to the robot.

### 2. The driver is frozen and the sensor is still sending

The sensor keeps streaming, every thread of the driver is asleep, and
nothing is logged. A working driver uses about 35 CPU ticks a second. A
frozen one uses none. The receiver (`unicam` in `/proc/interrupts`) still
counts on the order of 160 interrupts a second. At 17:00:50 every driver
thread was asleep while the receiver counted 163 interrupts in that
second. None of those threads was inside a camera, codec, or ISP call.

`scripts/picamera2_null_preview.py` is installed as picamera2's
`previews/null_preview.py` inside `driver-camera`, with the original beside
it as `null_preview.py.orig`. When the stream is started and no frame has
come for 1 s (4 s right after a start), it stops and starts the stream in
place, at most twice, and logs `birdie camera watchdog:` with how many
requests were unseen, held, and waiting. The driver process and
`ros2-camera` stay up. The file is lost when the container is recreated.
The commands to put it back are in `real_drone.md`.

Three real stalls happened with that file loaded, all in the cage:
17:24:08, 17:24:17, and 17:27:35 UTC. Each was seen after 1.0 s and the
frames were back about 0.2 s later. The log read "0 unseen, 0 held, 1
waiting", so the requests were stuck below picamera2.

Carrying the drone freezes this path. It froze three times on the walk to
the cage, and the 16:12 and 16:29 freezes came within seconds of a pick-up
or a set-down (IMU rates of 1.4 to 3.3 rad/s and jolts of 5 to 14 m/s2).
One freeze at 15:45 came with the drone still. After moving the drone,
wait for READY before arming. A hop at 15:47 flew with a frozen driver:
the tilt stayed level, the drone drifted, and the full turn found no duck.

If the in-place restart does not bring a frame, the driver uses no CPU and
the guard takes over. The guard stops `driver-camera`, runs a raw V4L2
capture until the receiver counts frames, starts the driver, waits 8 s, and
restarts `ros2-camera`. The bridge does not pick up a restarted driver by
itself. Before each recovery it writes `~/birdie-guard/stall-HHMMSS.txt`
with the thread stacks, the interrupt rate, and the last logs. A plain
driver restart has left the sensor silent. The raw capture is what gets
pixels moving again. The picture is often back 40 to 60 s after the guard
starts, because the bridge takes about 20 s to start.

### 3. The sensor is not sending pixels

`unicam` interrupts stay at 0. The driver log says "Camera frontend has
timed out" and tells you to check the connector. `dmesg` shows
`Detected resolution: 0x0`. The chip can still answer on I2C. This is not
the simulator key, and the in-place watchdog cannot fix it, because there
is no frame to restart into.

This happened at 17:26:20 as the second hop hit something and was disarmed.
Two in-place restarts did nothing. The guard's raw capture brought frames
back at 17:26:53 and again at 17:27:31. An earlier silent sensor, after the
hard landing at 14:40, stayed silent for about eight minutes into the next
boot and then started answering with no software change that explains it.

### The stop at 18:13, and the battery pull at 18:20

At 18:13:47 the drone had been sitting still. The IMU and the height then
show it being lifted to about 1 m and held there. The last camera frame
arrived within 0.2 s of that first movement. The page went to NO CAMERA.

Unplugging the charger is not what did this. The battery stayed connected.
The Pi had been up since 15:25 UTC and did not reboot. Pack voltage moved
smoothly from 16.30 V to 16.20 V. The Pi logged no undervoltage, and
`in0_lcrit_alarm` was 0. The charger and the lift happened in the same
second, so this one event cannot separate them. Every camera stop traced
that day followed a pick-up, the walk to the cage, or a crash. A static
discharge from a hand is possible. The stops after crashes involved no touch.

This was failure 3, not a frozen driver. The receiver counted 0 interrupts
through every guard capture after that. With the driver stopped, the chip
id at register `0x300A` read `5647` and the streaming register `0x0100`
read 1, so the chip was powered, answering, and reporting that it was
streaming, while no pixels reached the Pi. With the driver running, those
same I2C reads fail, because the driver holds the bus. The camera
regulator `cam1-reg` was `disabled` with 0 users while this was going on.
The watchdog logged "0 unseen, 0 held, 1 waiting" and then gave up.
`dmesg` ended at `Detected resolution: 0x0`.

A battery unplug and replug at 18:20 booted a new kernel (uptime reset)
and did not bring the sensor back. Interrupts stayed 0 from that boot
through 18:25, and every raw capture logged 0. Software on the Pi had
been cleared by the power cycle, which is why the ribbon and its
connectors are the remaining suspect. The next step is the battery
unplugged, the ribbon reseated at the Pi and at the camera, latch fully
closed, cable not creased, then power on. If it still stops when the drone
is handled, replace the ribbon, then the camera module.

Do not `rmmod ov5647` and do not `rmmod bcm2835_unicam_legacy`. Unloading
the unicam module has hung the kernel, and the recovery was another power
pull. Do not poke the CSI lane registers. A continuous-clock poke earlier
in the day left the line counters at zero.

Two other things broke on that 18:20 boot, both software:

- The guard called `docker inspect` before dockerd was up. The call never
  returned, so the guard cleared nothing and recovered nothing for about
  three minutes, until that `docker inspect` was killed. `scripts/birdie_guard.sh`
  now puts a time limit on every docker call. The copy on the Pi was
  updated the same day. A `dts` update does not refresh `~/birdie-guard/`;
  copy the script again if you change it.
- The laptop's SSH forward of port 9001 died with the reboot, and the
  flight script and the recorder were not running. `/tmp/dv` inside
  `ros2-mavros` was still the current package. The processes had to be
  started again. The watchdog file was still inside `driver-camera`,
  because that container was not recreated.

At 18:25 the page read disarmed, `STABILIZED`, status 3, about 15.9 V,
height 0.00 m, NO CAMERA, ready false. The flight script will refuse an
arm until frames are back. When pixels return, the page and the flight
script pick them up without a restart of their own. `ros2-camera` still
has to be up.

## Saved flight-controller parameters

These were read back after a reboot, so they are on the controller. Leave
them. The table and the reasons are in `real_drone.md`. The ones that get
broken by a "fix":

| Parameter | Leave it at | Why |
| --- | --- | --- |
| `COM_RC_OVERRIDE` | 0 | Mission Control publishes throttle 0 many times a second. Override 1 chopped a climb and kicked the mode back to `STABILIZED` |
| `NAV_RCL_ACT` | 0 | A missing stick must not command a return. Do not set it back to 2 |
| `COM_RC_IN_MODE` | 3 | Do not set it to 4 |
| `SENS_BOARD_Y_OFF` | 1.66 | Pitch trim. Raising it holds the nose up |
| `SENS_BOARD_X_OFF` | -0.25 | Roll trim. Raising it holds the right wing down |
| `COM_LOW_BAT_ACT` | 0 | On this board a land falls through to flight termination |
| `CBRK_SUPPLY_CHK` | 894281 | The board cannot see the 5 V rail. At 0 it will not arm |

Trim was checked disarmed, in `STABILIZED`, against the PX4 attitude. The
MAVROS IMU pitch has the opposite sign from that PX4 pitch. Do not write
trim while the status is 8 or the vehicle is armed. Do not put the trim
correction into the attitude quaternion. The bounce flights were too short
to justify another trim step.

## The Pi is full

Measured at 16:39 UTC, disarmed, as percent of one core. 400 fills the Pi.
The Pi was 92 percent busy, load average 13, 42.8 C, not throttled, at its
1.8 GHz maximum. Do not raise the clock.

| Process | Percent of one core |
| --- | --- |
| rosbridge | 72 |
| mavros | 64 |
| camera driver | 43 |
| flight script, waiting on the ground | 35 |
| altitude node | 26 |
| bottom time-of-flight driver and its bridge | 21 |
| `ros2-camera` | 14 |
| left and right time-of-flight, drivers and bridges | 13 |
| `record_metrics.py` | 9. The first version of this logger was 39, because it subscribed to the IMU, the height, and the stick |

Leave `zenoh-router`, `dtps`, `device-proxy`, and `dashboard` running.
Stopping the side time-of-flight containers would free about 13 percent.
Only the recorder and rosbridge read those topics. The flight script uses
the bottom sensor. That stop has not been done. Cutting the MAVROS plugin
list and slowing the bottom sensor or the camera are written down in
`real_drone.md` and have not been done either. Each of those needs a hover
before anyone trusts it.

The flow thread was the change that gave the control loop its time back.
The Pi was still near load 11 with the new code, disarmed.

## How to read a flight

`hold.jsonl` is what the script saw and sent, ten lines a second in flight
and one a second on the ground. `flight.jsonl` is what the flight controller
reported: accepted thrust, motor outputs, pack, mode, PX4 text, left and
right ranges. The script's own log is `/tmp/velocity-hold.log`. The guard
log is `~/birdie-guard/guard.log` on the Pi host, not in the container.
Logs can contain NUL bytes. Strip them before most tools will read the file.

A useful `hold.jsonl` row has `height`, `raw`, `thrust`, `k`, `climb`,
`pack`, `scale`, `vx`, `vy`, `flow`, `camera_age`, `flow_age`, `tick`,
`accel_z`, `jumps`, `duck`, `duck_h`, `duck_error`, and `phase`.

- `tick` near 0.05 s means the loop is at 20 Hz. `tick` near 0.19 s means
  it has fallen back to about 5 Hz.
- `camera_age` above 1 s means the picture is stale. Above 2 s the page
  should already say CAMERA STOPPED.
- `jumps` increasing means height steps were held back. A climb that was
  real does not increment it.
- `k` stuck at 0.50 with the drone below 0.25 m means the learning is not
  climbing, or the drone is already moving and the learning is correctly
  refusing to wind up. Read `climb` before deciding which.
- `thrust` at 0.42 while `raw` just stepped up is the old failure. The new
  gate is there so that step never becomes `climb`.
- `duck` staying 1 all the way to the target means code 3 never arrived.
  Read `duck_h`. 64 px in a 640-tall picture is a fraction of 0.10.
- `flow` false for seconds at a time means nothing is holding position.
  The tilt goes level and the drone drifts with whatever speed it has.
- Motors in `flight.jsonl` near 109 are idle. A channel near 2000 and
  another near 109 in the same sample is a large torque, which on this
  day meant contact.

## What is still open

- The camera. As of 18:25 UTC it had sent no pixels since 18:13:47, including
  through a full power cycle. The ribbon reseat had not been done.
- Whether the new altitude law, the height gate, the flow thread, and the
  64 px stop actually hover, hold position, and land short of the duck.
  The model and the on-Pi timing say they should. The drone has not flown
  them.
- What was under the drone in the second hop.
- The camera tilt, 60 degrees assumed against about 35 degrees in one
  still frame. Needs the carry test. Not changed.
- The 64 px stop, inferred from one hop. Needs the duck on a table.
- Why libcamera stops completing requests while the sensor is still
  streaming. The watchdog recovers that case in about 0.2 s. The cause is
  not known. A lost wake-up inside picamera2 does not, by itself, explain
  a stream that stays stopped: the request is appended before the wake-up
  byte, and the stream has six buffers.
- The 8 s circle fallback. It exists so a hop that never settles still
  searches. In the second hop it searched at 0.17 m.

## Do not

- Arm from a script or from the laptop.
- Run `safe_hover.py` on birdie. It arms, calls `AUTO.TAKEOFF`, and flies
  position setpoints. This airframe has nothing for PX4 to follow.
- Run `scripts/birdie_flight.py` at the same time as velocity hold. Both
  publish attitude.
- Run `sudo dts`.
- Change the velocity PID (`Kp` 0.15, `Ki` 0.03, `Kd` 0) except from a
  measured failure.
- Restore a 54 percent boost, a 47 percent floor, altitude `Kp` 0.30,
  altitude `Kd` 0.25, or 34 and 36 percent as a hover thrust.
- Put a constant pitch or roll bias in the quaternion, or change the board
  trim, or set `COM_RC_IN_MODE` to 4, or set `NAV_RCL_ACT` back to 2.
- Raise the CPU clock.
- Run the 8092 or 8093 viewers while 8091 is the flight page.
- Drop the rosbridge camera subscription when the page is idle.
- Unload `ov5647` or `bcm2835_unicam_legacy`.
- Stop the flight script with Ctrl-C while it is in `OFFBOARD`.
- Press KILL unless you need an immediate stop.
