# Real drone (birdie)

This branch adds the physical Duckiedrone path on top of the `camera-views`
simulator work. The simulator robot is `birdie123test`. The aircraft in the
lab is `birdie`, a Duckietown DD24-B on the `ente` image. They do not share a
controller. `packages/drone_vision/drone_vision/safe_hover.py` arms, calls
`AUTO.TAKEOFF`, and flies position setpoints. This airframe has no GPS, no
barometer, and no position estimate PX4 can use for that, so that program
must not be started on birdie.

The program that has been flying birdie is
[`scripts/birdie_flight.py`](../scripts/birdie_flight.py). It sits beside
MAVROS inside the `ros2-mavros` container. It does not arm, it does not
publish a manual stick, and it does not request `AUTO.LAND`. The pilot arms
from Mission Control. The motors spin as soon as the vehicle is armed.

`scripts/real_camera.py` is an earlier laptop viewer for the same camera. It
only reads pictures. Leave it stopped while a flight page is open. The page
that actually publishes the duck lock is
[`yolo-dashboard/server.py`](../yolo-dashboard/server.py), on port 8091.
The laptop runs that same file from `~/classes/cs1951r/yolo-dashboard/`.
The model weight stays beside the running copy and is not in this repository.
The wire format is documented below so the flight script can be read on its own.

## Aircraft

- Host name `birdie`. The address moves with DHCP. `birdie.local` and the
  Brown DNS name can point at a stale address. Confirm with SSH and
  `hostname` before copying files. One address that answered during this work
  was `128.148.140.76`.
- Flight controller: Diatone Mamba F405 MK2, USB `/dev/ttyACM0`. The product
  string alternates between `PX4 OmnibusF4SD` and `DiatoneMambaF405 MK2`
  across a reboot. Do not open the serial port while MAVROS holds it.
- PX4 is the Duckietown tag `dd24-mamba-f405-mk2-v1.15.4-1`, commit
  `d8c6892a0d16792305bc66b0bd965c4e2b60232f`, board
  `boards/diatone/mamba-f405-mk2`. `CONFIG_BOARD_CONSTRAINED_FLASH` is set, so
  there is no logger module and MAVLink FTP of `/fs/microsd/log` fails. There
  is no flight-controller ulog.
- The board has no barometer and no magnetometer (`SYS_HAS_MAG` is 0 in the
  board defaults). The companion time-of-flight sensor is not the PX4 local
  altitude. There is no GPS. PX4 therefore has no local position and no local
  altitude.
- The board cannot measure current. Used milliamp-hours and remaining flight
  time stay empty. Voltage sag under throttle is what the battery failsafe
  sees. A 4S pack is empty at about 14.0 V (`BAT1_N_CELLS` 4, `BAT1_V_EMPTY`
  3.5, `BAT1_V_DIV` 11.0, `BAT1_CAPACITY` 1500). `CBRK_SUPPLY_CHK` stays
  `894281` because the board also cannot measure the 5 V supply. With that
  breaker at 0 the vehicle refuses to arm.
- Companion stack: ROS 2 Jazzy and MAVROS in
  `duckietown/dt-ros2-interface:ente-arm64v8`. Official bring-up is `dts` as a
  normal user. Do not run `sudo dts`.

Mission Control is `http://<robot-ip>/dashboard/robot/mission_control/`. On
that page, Space disarms, including in the air. The on-screen throttle is not
what this script flies. The dashboard KILL button is MAVLink command 400 with
param2 `21196`. That force-disarms and can latch a manual lockdown. It is not
command 185. Command 185 (`DO_FLIGHTTERMINATION`) is the commander path that
enters flight termination directly. Do not send it.

## What the flight script does

After the pilot arms, the script streams an attitude and a thrust on
`/mavros/setpoint_raw/attitude` (`AttitudeTarget`, best effort, type mask 7:
ignore body rates, use the quaternion and the thrust). It requests `OFFBOARD`
only after 1.2 seconds. The flight controller's spool-up
(`COM_SPOOLUP_TIME`) is 1.0 second, and a mode change during that second was
present on an early lock. The script keeps requesting `STABILIZED` while it
is disarmed and not in flight termination.

The quaternion is roll, pitch, and yaw. Roll and pitch commands stay at 0
except for a nose-down pitch of 0.03 rad during the approach. Level comes
from the board trim, not from a bias in this quaternion. Yaw is the heading
captured when the pilot arms, plus the turn the script has commanded since
then. If the body is more than about 0.5 rad away from that command, the
command rebases onto the IMU once so it cannot wind off on its own. Following
the live IMU yaw on every tick was tried and removed: every disturbance
became the new setpoint, and a skim walked into the corner.

With no height reading, thrust ramps to 50 percent and stays there. A missing
reading is not treated as "still on the floor." The hop that sat in the
top-right corner held 48 percent with no height for 20 seconds, then the
script cut to 34 percent and latched that cut until disarm. That cut is gone.
Above a real 0.65 m, or while climbing faster than about 0.4 m/s, thrust
eases toward 44 percent. It does not step between 42 and 56 percent.

Thrust is a fraction of full throttle, already scaled by MAVROS. The plugin
starts with `thrust_scaling` as NaN, and a NaN scale makes MAVROS drop every
attitude message, so the mode stays `STABILIZED` and the props stay at idle.
The value in `px4_config.yaml` does not reach the running node. The script
sets `thrust_scaling` to 1 at startup.

The height target is 0.50 m. Three feet is 0.91 m. Thrust starts at 46
percent and is not allowed above 50 percent. With no height reading it holds
50 percent. It does not give up after 20 seconds. Above a real 0.65 m, or
while climbing faster than about 0.4 m/s, it eases toward 44 percent. A
height a little above 0.50 m eases down. A height under about 0.40 m may
climb back, slowly, and only up to 50 percent. It does not climb to 56
percent to chase a missing reading.

The 8 second still hover earns time only while a fresh height stays between
about 0.35 m and 0.65 m. One noisy sample does not wipe that time. A full
second outside the band starts it over, and only before the 8 seconds are
done. After that, leaving the band pauses the turn and does not restart the
8 seconds. The search is one slow circle (0.18 rad/s) measured from the IMU,
so the circle ends when the aircraft has actually turned. If the duck is
centered for 0.4 seconds, the scan stops and that IMU heading is kept. A
positive image error means the duck is on the right, and the yaw command is
the opposite sign. The script then turns back to the best heading it saw,
faces the duck and leans forward. When the duck is at the stopping distance
and centered, it holds still for one second and then lands. It also lands
when a full circle finds no duck, or when the mission reaches 120 seconds.

## Duck message

The laptop page publishes `std_msgs/Float32MultiArray` on
`/drone_vision/yolo_detection`. A sample older than 0.8 seconds is ignored.
The fields match the simulator detector:

| Index | Meaning |
| --- | --- |
| 0 | class id |
| 1 | confidence |
| 2 | center x, 0 to 1 |
| 3 | center y, 0 to 1 |
| 4 | horizontal error, positive to the right, about -1 to 1 |
| 5 | vertical error |
| 6 | box width, fraction of the image |
| 7 | box height, fraction of the image |
| 8 | range code |

Range codes: 1 in range, 2 too far, 3 close, 4 touching the edge. The script
treats 1, 2 and 3 as a lock. It approaches on 1 and 2. On 3 it faces the
duck, stops for one second, and lands. 4 is "not a lock." Centered means the
horizontal error is inside 0.18.

Close is a box at least 64 px tall in the 640 px picture (`DUCK_STOP_H` in
`server.py`), including a box cut off by the border when the part that shows
is that tall. Until 2026-12-03 the rule was 260 px, which is a duck 8 cm from
the lens. From 0.3 m up, a duck on the floor is never nearer than about
0.25 m, so code 3 never came and the drone flew into the duck. That hop
began its approach with the box about 48 px tall and flew at least 0.6 m
before it touched. 64 px is about three quarters of that starting distance.
It has not been checked against a ruler. The flight trace now records the
box height (`duck_h`, a fraction of the picture) on every line.
A positive error yaws the other way, so a duck on the right turns the nose right.

The live page is `http://127.0.0.1:8091/`. Frames come through an SSH tunnel
to the Pi rosbridge, `ws://127.0.0.1:9001`, topic
`/birdie/camera_node/image/compressed`. The page subscribes with
`"compression": "cbor-raw"`, so rosbridge hands over the serialized ROS
message as binary and the page unpacks the JPEG itself. That shows 25 to 30
frames a second, 50 to 130 ms old. The JSON form held it to about 12 frames a
second, 370 ms late: for every frame rosbridge first built a text dump of the
whole 36 KB image (`CompressedImage.__repr__` under
`msg_instance_type_repr`), so it could not keep up with the camera and its
10-message queue stayed full. `CAMERA_ENCODING=json` brings the old path
back. A frame older than about 400 ms is discarded without closing the
subscription. Do not run the extra viewers on ports 8092 and 8093 at the
same time.

The detector is YOLOE (`yoloe-11s-seg.pt`) prompted for `rubber duck` and
`doll`. Stock COCO YOLO called the doll a teddy bear and missed the duck or
called it a traffic light. A yellow box that also contains an orange beak is
labeled rubber duck. A yellow tape measure can take the same label. Do not
arm toward that.

Mission Control's camera block polls `http://127.0.0.1:8091/frame.jpg`, so
the dashboard shows the boxes when that page is running.

## Height sensor

The script subscribes to `/birdie/altitude_node/altitude`
(`sensor_msgs/Range`). The bottom sensor is a VL53L1X on `/dev/i2c-23` at
`0x29`. A good chip id is `ea cc 10`. On the floor the raw range is about
0.018 m, and the altitude node publishes 0 because its minimum range is 0.04
m. The script ignores readings under 0.05 m, so a valid height appears only
after liftoff. A reading that steps further than the drone can move in one
sample (0.05 m plus 1.0 m/s times the sample gap) is held back, and the last
height is kept. If the new reading is still there after 0.5 s it becomes the
height, and the altitude law is told not to read that step as a climb. A
climb or a fall of 1 m/s passes, because each sample then moves about 0.03 m.
The first reading after a second of silence is taken as it is. The old filter
rejected any jump over 0.25 m and never updated, so the log showed the cage
ceiling while the thrust loop still thought the drone was low and kept
climbing. The rule after that ignored only jumps over 0.40 m.

The driver container can look healthy while its log says `I2C error. The
sensor is not responding.` A direct id read can succeed in that state and the
ROS topic can still be silent. Restart `driver-tof-bottom`, then
`ros2-tof-bottom` and `altitude`, and confirm the topic is publishing before
a flight that is supposed to hold 0.50 m. Do not leave the driver stopped.

The cage ceiling is about 2.0 to 2.1 m.

## Saved flight-controller parameters

These were read back after a reboot, so they are on the flight controller and
not only in RAM. Leave them there.

| Parameter | Saved value | Why |
| --- | --- | --- |
| `COM_LOW_BAT_ACT` | 0 (Warning) | Land falls through to flight termination on this board |
| `COM_FLTT_LOW_ACT` | 1 (Warning) | Return has the same fallthrough |
| `COM_RC_OVERRIDE` | 0 | Mission Control publishes throttle 0 many times a second. Override 1 chopped the climb and kicked the mode back to `STABILIZED` |
| `NAV_RCL_ACT` | 0 (Disabled) | A missing stick must not command a return |
| `COM_RC_IN_MODE` | 3 | Do not set this to 4 |
| `COM_OBL_RC_ACT` | 0 (Position) | Offboard loss enters a path that can stop at `STABILIZED` |
| `COM_OF_LOSS_T` | 1.0 | |
| `COM_SPOOLUP_TIME` | 1.0 | |
| `CBRK_FLIGHTTERM` | 121212 | Turns the failure-detector critical action into a warning. It does not stop the Land/Return fallthrough |
| `CBRK_SUPPLY_CHK` | 894281 | Required to arm |
| `FD_FAIL_P`, `FD_FAIL_R` | 0 | Disables the attitude failure check |
| `SENS_BOARD_Y_OFF` | 1.66 | Pitch trim |
| `SENS_BOARD_X_OFF` | -0.25 | Roll trim |

`COM_RCL_EXCEPT` is 4, which ignores RC loss in `OFFBOARD`.

## Why a low battery reading terminated the flight

PX4 custom mode `655360` is `0x000A0000`. The main mode lives in bits 16–23,
and 10 is `PX4_CUSTOM_MAIN_MODE_TERMINATION`. Heartbeat `system_status` 8 is
`MAV_STATE_FLIGHT_TERMINATION`. The motors are off and the vehicle is
disarmed. The script will not ask for `STABILIZED` in that state, because a
failsafe terminate does not clear on a mode change. Command 246 with param1 1
reboots the flight controller. USB drops, then `/dev/ttyACM0` returns. Set
`STABILIZED` after the port is back and wait until the heartbeat is disarmed,
mode `STABILIZED`, status 3.

The failsafe action selector falls through PosCtrl, AltCtrl, Stabilized,
Hold, Return, Land, Descend, and then Terminate when the selected action
cannot run. Land needs local position and local altitude. Descend needs
attitude, rates, and local altitude. This board has neither local position
nor local altitude, so Land and Descend cannot run and the selector ends at
Terminate. The comment in that firmware's `framework.cpp` says that if
Stabilized is not available the result is Terminate. Battery Land and
remaining-time Return enter the switch below Stabilized, so they skip it.

`COM_LOW_BAT_ACT` was 2 (Land) and `COM_FLTT_LOW_ACT` was 3 (Return). Both
are now the warning values in the table above. The hop that died about a
second after takeoff climbed through about 0.07 m and 0.17 m at 47 to 52
percent, then locked. The pack was near 15 V at rest. Under throttle the
voltage sags, the current sensor does not exist, and the sag is read as an
empty pack. After the motors stop, the voltage recovers, so a later reading
near 15 V does not disprove the sag. The next hop disarmed normally instead
of locking. That is one flight, not a long proof. Do not put Land or Return
back.

Offboard-loss action Position enters higher in the same switch and can stop
at Stabilized, so loss of the script alone should not be what terminates.
Command 176 (`DO_SET_MODE`) shows up in the MAVROS log as an unexpected
command with result 0. An unknown custom mode in that handler does not enter
termination. No command 185 was seen on the flights that locked.

`CBRK_FLIGHTTERM` 121212 does not cover this path. During the first second
after arm, a critical failure detector disarms instead of terminating.
`FD_FAIL_P` and `FD_FAIL_R` at 0 disable the attitude check.

## Why the hover bounced into the cage

Thrust on this airframe is very sensitive to the pack.

- On a tired pack, 50 percent held about 0.15 m.
- On a full pack, 50 percent climbed from under 0.1 m to about 1 m in a
  second and reached the cage ceiling, about 2.1 m.
- The hop after the height sensor came back reached a logged 2.10 m while the
  thrust was still 50 percent, then swung between about 42 and 56 percent.
  Each time the reading looked low the script added thrust, and each time it
  looked high the script cut to the floor of the slew. That is the up-down
  loop. An earlier loop was the same bug at a smaller step, 48 percent versus
  45 percent around 0.25 m.
- A hover that the pilot liked held with no height reading, a little above
  the target. Two seconds later the script stepped from 50 percent to 34
  percent and stayed there, so it could not climb back. That blind cut is
  gone.

The current limit is 50 percent, and the cut starts at 0.65 m rather than
waiting for 0.91 m. Do not restore a thrust step that depends on crossing a
height line, and do not put the climb back up to 56 percent.

## The two duck hops of 2026-12-03

Both hops are in `hold.jsonl` and `flight.jsonl` at 17:24:54 and 17:25:53 UTC.

The first hop settled at 0.31 to 0.33 m, turned 37 degrees to the duck, and
approached for 3.5 s. The duck code stayed 1 the whole way. At 17:25:08.9
one motor command fell to 451 while another rose to 1366 and the heading
moved 11 degrees against the command: the drone had reached the duck. The
landing rule could not fire (see Duck message).

The second hop never held its height. The reading stepped between about
0.15 m and 0.35 m inside 0.1 to 0.2 s, at least eight times. The drone cannot
move that fast. Each upward step read as a climb of 1 m/s or more, the brake
took the thrust to the 42 percent floor (motor commands fell from about 1050
to 900), and the drone touched the floor at 17:26:00.5 and 17:26:07.1. The
circle started on the 8 second rule with the drone at 0.17 m. From 17:26:11.8
the flow was invalid for six seconds, so nothing held position, and at
17:26:15.8 the motors show a hit (commands 1738, 1999, 270, 109) with the
side sensors reading 0.20 m. What made the reading step is not known. The
side sensors, the camera and the IMU were not recorded finely enough to say
whether an object was under the drone.

Three things were wrong in both hops:

- The control loop ran at about 5 Hz, not 20. A trace line came every 0.19 s
  and the camera frame was 0.16 to 0.44 s old at each tick. The flow on a
  full-size frame took about 150 ms and ran on the control thread.
- The altitude law was at its 50 percent ceiling for 61 and 65 percent of the
  samples, and the drone hung at 0.17 to 0.20 m on the ground cushion.
- Nothing stopped the approach before the duck.

Changed after these hops, none of it flown yet: the flow thread and the
half-size picture, the height step rule, the smoothed and capped brake, the
learned thrust up to 52 percent with a 53 percent ceiling, and the stop at a
64 px duck. The trace now records the tick gap, the vertical acceleration,
the held height steps, and the duck box.

Not settled:

- The camera tilt. The flow assumes 60 degrees below the horizon. A still
  frame taken on a table on 2026-12-03, with the drone level, shows the far
  edge of the table 30 degrees above the picture center, which puts the tilt
  near 35 degrees. With 60 assumed and 35 real, the flow reads a forward
  speed 20 percent low, reads a 0.3 m/s climb as 0.085 m/s forward, and
  reads the 0.45 rad/s search turn as 0.11 m/s sideways. The value was not
  changed. The check is the carry test in `velocity_hold.md`: carry the drone
  one measured metre at 0.3 m and compare "moved fwd".
- The stopping distance, for the same reason: the duck's real size and the
  lens are not calibrated.

## Trim

A slow slide in `STABILIZED` with the sticks centered is the level reference.
`SENS_BOARD_Y_OFF` is pitch and `SENS_BOARD_X_OFF` is roll. Leave the rotor
mixer and the rate PIDs alone. Read the live values before writing, add a
small delta, and stay within a few degrees of the level calibration (Y about
0.95, X about -0.66).

Checked on this aircraft against the PX4 attitude, disarmed and sitting
still:

- Raising Y makes the PX4 pitch more negative. The controller holds the nose
  up, which counters a slide forward. Raising Y too far makes it slide
  backward.
- Raising X makes the PX4 roll more negative. The controller holds the right
  wing down, which counters a slide to the drone's left. Raising X too far
  makes it slide right.

The MAVROS IMU pitch has the opposite sign from that PX4 pitch. Use the
MAVLink attitude when checking a trim change. Set the parameters with
`ParamSetV2` (type 3, double, force set) and save with command 245 param1 1.
Do the check disarmed in `STABILIZED`. Do not write trim while the status is
8 or the vehicle is armed.

History of the saved values: Y 1.7 slid backward. Y 1.4 and Y 1.55 slid
forward. Y 1.62 was the half step. The pilot then reported a slight slide
forward and a slight slide left, so Y went from 1.62 to 1.66 and X from -0.30
to -0.25. Those are the saved values. The bounce flights were too short and
too high to justify another trim step. Do not put that correction in the
attitude quaternion.

## Running it

The duck mission is not this script. Start the session from
[real-drone/README.md](real-drone/README.md), and see
[real-drone/files.md](real-drone/files.md) for what each file does. The
commands below start the older `scripts/birdie_flight.py`. Do not run that
at the same time as `velocity_hold.flight birdie fly`. Both publish attitude.

Copy the script into the companion and start one process. A second copy also
publishes setpoints. The shell line matches `birdie_flight`, so kill the
python process and its shell parent, then confirm one pair is left.

```bash
docker cp birdie_flight.py ros2-mavros:/tmp/birdie_flight.py
docker exec ros2-mavros bash -lc 'ps -eo pid,cmd | awk "/birdie_flight/ && !/awk/ {print \$1}" | xargs -r kill -9'
docker exec -d ros2-mavros bash -lc 'source /opt/ros/jazzy/setup.bash && python3 -u /tmp/birdie_flight.py >/tmp/birdie-flight.log 2>&1'
```

`/tmp` inside the container survives a container restart. The log is
`/tmp/birdie-flight.log`. Ready to arm means the log is the disarmed waiting
line, the heartbeat is `STABILIZED` with status 3, and the downward height
topic is publishing. Status 0 after a reboot usually means Mission Control is
not publishing the joystick. Open the mission-control page and wait for
status 3. Status 8 means it is locked. Do not arm. Reboot the flight
controller with command 246, then set `STABILIZED` and confirm status 3.

A flight needs a TA, goggles, and the props clear. Space disarms. The script
will climb when the pilot arms.

The last state written down after an emergency stop was disarmed, with the
mode string still `OFFBOARD` and system status 0, and the flight script
stopped. That stop was command 400 param2 `21196`, and the controller
accepted it (`success` true, result 0). Set `STABILIZED` and see status 3
before another arm.

## Sensors that go quiet

A Duckiematrix that attaches to birdie writes `hil/connection` into the
robot's key-value store on port 11411. That port is open to the lab network.
While the key is set, the camera driver and the time-of-flight drivers drop
their real readings and wait for the simulator. The camera driver keeps
capturing and never logs "Published the first image". The height topic stops
too. Read the key and clear it on the Pi:

```bash
curl -s http://localhost:11411/data/hil/connection/
curl -s -X POST -H 'Content-Type: application/json' --data null http://localhost:11411/data/hil/connection/
```

`scripts/birdie_guard.sh` does that every second. It is installed on the Pi
at `~/birdie-guard/guard.sh`, started from duckie's crontab at boot, and it
logs to `~/birdie-guard/guard.log`.

The camera driver can also freeze while the sensor keeps streaming. Its main
thread waits inside `capture_array`, nothing is logged, and its own
stale-stream check cannot run. A working driver uses about 35 CPU ticks a
second and a frozen one uses none. Every 5 seconds the guard compares the
driver's CPU ticks. Under 15 ticks it stops `driver-camera`, runs a plain
V4L2 capture until the receiver counts frames, starts the driver, waits 8
seconds, and restarts `ros2-camera`. The capture matters: at 16:12 on
2026-12-03 the driver froze by itself and three plain restarts in a row left
the sensor silent (no `unicam` interrupts, "Camera frontend has timed out").
A raw capture with the driver stopped got frames at once and the driver
streamed after it. The ROS camera bridge does not pick a restarted driver up
by itself, so the driver alone leaves the ROS image topic empty. The picture
is back 40 to 60 seconds after a freeze: the bridge needs about 20 seconds to
start. A driver that freezes again is recovered from 20 seconds after the last
recovery ended.

### Stream watchdog inside the driver

The guard takes most of a minute. `scripts/picamera2_null_preview.py` is a
faster first step. It is picamera2 0.3.36's `previews/null_preview.py` with a
watchdog in `thread_func`, the camera event loop and the one thread that
still runs during a freeze. When the stream is started and no frame has
arrived for 1 second (4 seconds after a start), it stops and starts the
stream in place, at most twice, and logs
`birdie camera watchdog: no frame for N s, restarting the stream ...` with
how many requests were unseen, held and waiting. The driver process, its
shared memory and `ros2-camera` stay up. If two restarts bring no frame it
goes quiet, the driver uses no CPU, and the guard recovers it as before.

It is installed in the `driver-camera` container, with the original beside
it as `null_preview.py.orig`. The file is in the container's own layer: it
survives a restart and is lost when the container is recreated (a `dts`
update). To put it back, then restart the driver the way the guard does:

```bash
D=/usr/local/lib/python3.12/dist-packages/picamera2/previews
docker cp picamera2_null_preview.py driver-camera:/tmp/null_preview.new
docker exec driver-camera sh -c "[ -f $D/null_preview.py.orig ] || cp -p $D/null_preview.py $D/null_preview.py.orig; python3 -m py_compile /tmp/null_preview.new && cp /tmp/null_preview.new $D/null_preview.py"
```

`docker exec driver-camera touch /tmp/birdie-camera-restart` runs one
restart on purpose. On 2026-12-03 that took well under a second: the page
never fell below 20 fps in any one-second window, the flight script's
picture age stayed under 0.05 s, and neither container restarted.
`packages/drone_vision/test/test_camera_watchdog.py` drives the same file
against a stand-in camera.

Three real stalls have happened with this file loaded, all on 2026-12-03 in
the cage: 17:24:08, 17:24:17 and 17:27:35 UTC. Each was seen after 1.0 s and
the frames were back about 0.2 s after the restart. The log line read "0
unseen, 0 held, 1 waiting" each time, so the requests were stuck below
picamera2. At 17:26:20, as the second duck hop hit something and was
disarmed, the sensor went silent instead. Two restarts in place did not bring
it back, and the guard's raw capture did, at 17:26:53 and again at 17:27:31.

### What a freeze looks like

At 17:00:50 every thread of the driver was asleep: the main thread in
`capture_array` waiting for its job, picamera2's two threads in `select`,
and libcamera's two threads in `poll`. None was inside a camera, codec or
ISP call in the kernel. The receiver still counted 163 interrupts in that
second, so the sensor was sending frames and libcamera was completing no
requests.

One reading is a lost wake-up inside picamera2: a completed request sits in
its list and nothing wakes the event loop. Reading the code does not support
that as the whole story. The listen thread appends the request and then
writes the wake-up byte, and the event loop drains the pipe and then takes
the list, so a request cannot be stranded that way. The stream also has six
buffers, so one stranded request would be picked up with the next frame
33 ms later. A stream that stays stopped needs all six buffers out of
circulation. The watchdog's log line prints the three list lengths at the
next freeze. All zero means the requests are stuck or dropped below
picamera2. The patched loop also takes requests on every 200 ms timeout, so
a lost wake-up, if there is one, heals by itself.

The 8091 page dims a picture older than 2 seconds and writes "CAMERA STOPPED"
across its middle, adds "NO CAMERA" to the flight line, and drops READY. The
notice is in the middle because the Mission Control camera block crops the top
and bottom of the tall picture; a notice in the top band was cut off there,
and the block looked frozen with no reason given.

Before each recovery the guard saves `~/birdie-guard/stall-HHMMSS.txt`: what
every thread of the driver was waiting on (kernel stacks, and Python stacks
when py-spy is at `/tmp/pyspy/bin/py-spy`), the receiver interrupt rate, and
the last driver and kernel log lines.

Two of the three unprompted freezes on 2026-12-03 (16:12 and 16:29 UTC) came
within seconds of the drone being picked up or set down: the IMU shows 1.4
to 3.3 rad/s and jolts of 5 to 14 m/s2 just before each. The third (15:45)
came with the drone still. It did not freeze while it sat untouched.

Carrying the drone to the cage at 17:00 UTC froze it three times in a row.
It was picked up at 17:00:03 and the picture stopped at 17:00:45. The two
drivers the guard started while it was still being carried each froze within
seconds, and the picture came back at 17:03:42, a minute after it was set
down. The receiver counted 160 interrupts a second through each freeze, the
same as when it works, so the sensor was still sending frames. After moving
the drone, wait for READY on the page before arming.

A frontend timeout with `Detected resolution: 0x0` in
`v4l2-ctl -d /dev/video0 --log-status` is a different fault. The sensor is not
sending pixels, and the simulator key has nothing to do with it. Do not unload
`bcm2835_unicam_legacy` to chase it. That unload hung the kernel.

At 18:13:47 UTC the drone was lifted off the charger and the last frame
arrived within 0.2 s. The battery stayed connected, the Pi did not reboot,
and the pack voltage did not dip. The chip still answered (`0x300A` read
`5647`, streaming register `0x0100` read 1) and the receiver counted 0
interrupts. A battery pull at 18:20 booted a new kernel and the receiver
was still at 0 at 18:25. The full account, including the guard hanging on
`docker inspect` at that boot, is in
[real-drone/what-we-know.md](real-drone/what-we-know.md).

## CPU on the Pi

Measured at 16:39 UTC on 2026-12-03, disarmed, as percent of one core (400
fills the Pi). The Pi was 92 percent busy, load average 13, 42.8 C, not
throttled, at its 1.8 GHz maximum.

| Process | Percent of one core |
|---|---|
| rosbridge | 72 |
| mavros | 64 |
| camera driver | 43 |
| flight script, waiting on the ground | 35 |
| altitude node | 26 |
| `ros2-camera` | 14 |
| bottom ToF driver and its ROS bridge | 21 |
| left and right ToF drivers and bridges | 13 |
| `scripts/record_metrics.py` | 9 (the old logger was 39) |
| `dtps` | 5 |

Not done, and what each would take:

- Stop `driver-tof-left`, `ros2-tof-left`, `driver-tof-right` and
  `ros2-tof-right`: 13 percent. Only the recorder and rosbridge read those
  topics; the flight script and mavros use the bottom sensor. Their restart
  policy is `unless-stopped`, so a stopped one stays stopped across a reboot
  until `docker start`. The same is true of `driver-tof-top` and
  `ros2-tof-top`, stopped on 2026-12-03 because no top sensor is fitted.
- Cut the mavros `plugin_allowlist` in `px4_config.yaml` to `imu`,
  `sys_status`, `sys_time`, `command`, `manual_control`, `setpoint_raw`,
  `distance_sensor` and `param`: about 10 percent, estimated. Needs a mavros
  restart and a hover test.
- Bottom ToF from 30 Hz to its 10 Hz preset: several percent. Height updates
  go from 33 ms to 100 ms, so it needs a hover test.
- Camera from 30 to 15 fps in
  `/data/config/node/camera_driver_front_center/birdie.yaml`: unmeasured,
  and the page drops to 15 fps.

Leave `zenoh-router`, `dtps`, `device-proxy` and `dashboard` running.

## Files on this branch

The list of what runs, and what to leave stopped, is
[real-drone/files.md](real-drone/files.md).

- `scripts/birdie_guard.sh` keeps the real camera and height publishing. See
  "Sensors that go quiet".
- `scripts/picamera2_null_preview.py` is the camera library file with the
  stream watchdog. It goes inside the `driver-camera` container. See "Stream
  watchdog inside the driver".
- `scripts/record_metrics.py` is the read-only recorder. It runs inside
  `ros2-mavros` and writes what the flight controller reports (accepted
  thrust, motor outputs, pack, mode, PX4 text) to
  `/tmp/birdie-metrics/flight.jsonl`. Start it with
  `python3 -u /tmp/record_metrics.py` after `docker cp`.
- `scripts/birdie_flight.py` is the earlier physical flight script. The
  duck mission is `drone_vision.velocity_hold.flight birdie fly`; see
  `docs/velocity_hold.md`. Run one or the other, never both.
- `scripts/real_camera.py` is the earlier read-only camera page on port 8093.
  Its bridge address is a DHCP address from one session. Leave the process
  stopped during a flight.
- `packages/drone_vision/drone_vision/yolo_infer.py` is the ROS-free YOLOv8n
  pass used by that camera page. The flight page uses YOLOE instead, because
  YOLOv8n does not name the rubber duck.
