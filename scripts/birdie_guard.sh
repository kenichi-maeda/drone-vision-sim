#!/bin/bash
# Keeps the real sensors on birdie publishing. Runs on the Pi host as duckie.
#
# A Duckiematrix that attaches to birdie writes hil/connection into the robot's
# key-value store. While that key is set, the camera and time-of-flight drivers
# drop their real readings and wait for the simulator, so the picture and the
# height both stop. This clears the key within a second.
#
# The camera driver also stays up, and silent, when libcamera stops handing it
# frames. Its main thread then waits inside capture_array forever, so its own
# stale-stream monitor never runs. A working driver uses about 35 CPU ticks a
# second and a stalled one uses none, so a driver that used almost no CPU over
# the last few seconds is recovered. The ROS camera bridge is restarted after
# it, because it does not reconnect by itself.
#
# Carrying the drone froze three drivers in a row on 2026-12-03, each within
# seconds of starting. A new driver publishes 5 to 16 s after it starts and is
# about 12 s old when a recovery ends, so it is checked again from 20 s after
# that. Waiting 45 s only left the picture dark for longer.
#
# Every docker call has a time limit. On the 18:20 boot of 2026-12-03 the guard
# asked docker for the driver's pid before dockerd was up. That call never
# returned, and the guard did nothing for three minutes until it was killed.

KEY_URL="http://localhost:11411/data/hil/connection/"
LOG="${BIRDIE_GUARD_LOG:-$HOME/birdie-guard/guard.log}"
RESTART_GAP_S=20
DRIVER_CHECK_EVERY=5
STALLED_TICKS=15

mkdir -p "$(dirname "$LOG")"
echo "$(date -Is) guard started" >> "$LOG"

frames_seen() {
    awk '/unicam/ {print $2}' /proc/interrupts
}

# Restarting the driver alone left the sensor silent three times in a row on
# 2026-12-03 (no unicam interrupts, "Camera frontend has timed out"). A plain
# V4L2 capture with the driver stopped got frames at once, and the driver
# streamed after it. So: stop the driver, run that capture until the receiver
# counts frames, start the driver, then restart the ROS camera bridge.
# Why the driver freezes is not known yet. Save what each of its threads was
# doing before it is stopped: user stacks (py-spy, when it is installed),
# kernel stacks, the receiver interrupt rate, and the last log and kernel lines.
save_stall() {
    out="$HOME/birdie-guard/stall-$(date +%H%M%S).txt"
    {
        date -Is; uptime
        a=$(frames_seen); sleep 1; b=$(frames_seen)
        echo "receiver interrupts in 1 s: $((b - a))"
        echo "== threads: name, state, cpu ticks, kernel wait =="
        for task in /proc/"$1"/task/*; do
            echo "$(basename "$task") $(cat "$task/comm") $(awk '{print $3, $14 + $15}' "$task/stat") $(sudo -n cat "$task/wchan" 2>/dev/null)"
        done
        echo "== kernel stacks =="
        for task in /proc/"$1"/task/*; do
            echo "-- $(basename "$task") $(cat "$task/comm")"
            sudo -n cat "$task/stack" 2>/dev/null
        done
        echo "== python stacks =="
        [ -x /tmp/pyspy/bin/py-spy ] && sudo -n timeout 10 /tmp/pyspy/bin/py-spy dump --pid "$1"
        echo "== driver log =="
        timeout 10 docker logs --tail 12 driver-camera 2>&1 | tr -d '\000'
        echo "== kernel log =="
        dmesg | tail -n 12
    } > "$out" 2>&1
    echo "$(date -Is) saved $out" >> "$LOG"
}

recover_camera() {
    # A frozen driver does not answer the stop signal, so do not wait long for it.
    timeout 20 docker stop -t 2 driver-camera > /dev/null 2>&1
    for try in 1 2 3; do
        before=$(frames_seen)
        sudo -n timeout 5 v4l2-ctl -d /dev/video0 \
            --set-fmt-video=width=640,height=480,pixelformat=pGAA \
            --stream-mmap --stream-count=5 --stream-to=/dev/null > /dev/null 2>&1
        after=$(frames_seen)
        echo "$(date -Is) raw capture $try: $((after - before)) receiver interrupts" >> "$LOG"
        [ $((after - before)) -gt 0 ] && break
    done
    timeout 30 docker start driver-camera > /dev/null 2>&1
    sleep 8
    timeout 30 docker restart -t 3 ros2-camera > /dev/null 2>&1
    echo "$(date -Is) driver-camera and ros2-camera restarted" >> "$LOG"
}

last_restart=$(date +%s)
last_pid=""
last_ticks=""
tick=0
while true; do
    value=$(curl -s -m 2 "$KEY_URL")
    if [ -n "$value" ] && [ "$value" != "null" ]; then
        curl -s -m 2 -o /dev/null -X POST -H "Content-Type: application/json" --data "null" "$KEY_URL"
        echo "$(date -Is) cleared simulator hookup: $value" >> "$LOG"
    fi

    tick=$((tick + 1))
    if [ $((tick % DRIVER_CHECK_EVERY)) -eq 0 ]; then
        pid=$(timeout 5 docker inspect -f '{{.State.Pid}}' driver-camera 2>/dev/null)
        ticks=""
        if [ -n "$pid" ] && [ "$pid" != "0" ]; then
            ticks=$(awk '{print $14 + $15}' "/proc/$pid/stat" 2>/dev/null)
        fi
        now=$(date +%s)
        if [ -n "$ticks" ] && [ "$pid" = "$last_pid" ] && [ -n "$last_ticks" ] \
            && [ $((ticks - last_ticks)) -lt "$STALLED_TICKS" ] \
            && [ $((now - last_restart)) -ge "$RESTART_GAP_S" ]; then
            echo "$(date -Is) camera driver stalled ($((ticks - last_ticks)) ticks), recovering" >> "$LOG"
            save_stall "$pid"
            recover_camera
            last_restart=$(date +%s)
            pid=""
            ticks=""
        fi
        last_pid=$pid
        last_ticks=$ticks
    fi
    sleep 1
done
