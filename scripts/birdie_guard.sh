#!/bin/bash
# Keeps the real sensors on birdie publishing. Runs on the Pi host as duckie.
#
# A Duckiematrix that attaches to birdie writes hil/connection into the robot's
# key-value store. While that key is set, the camera and time-of-flight drivers
# drop their real readings and wait for the simulator, so the picture and the
# height both stop. This clears the key within a second.
#
# The camera driver also stays up, and silent, after libcamera reports a
# frontend timeout. That case gets a driver restart, at most every 30 seconds.

KEY_URL="http://localhost:11411/data/hil/connection/"
LOG="${BIRDIE_GUARD_LOG:-$HOME/birdie-guard/guard.log}"
RESTART_GAP_S=30
DRIVER_CHECK_EVERY=5

mkdir -p "$(dirname "$LOG")"
echo "$(date -Is) guard started" >> "$LOG"

last_restart=0
tick=0
while true; do
    value=$(curl -s -m 2 "$KEY_URL")
    if [ -n "$value" ] && [ "$value" != "null" ]; then
        curl -s -m 2 -o /dev/null -X POST -H "Content-Type: application/json" --data "null" "$KEY_URL"
        echo "$(date -Is) cleared simulator hookup: $value" >> "$LOG"
    fi

    tick=$((tick + 1))
    if [ $((tick % DRIVER_CHECK_EVERY)) -eq 0 ]; then
        now=$(date +%s)
        if [ $((now - last_restart)) -ge "$RESTART_GAP_S" ] \
            && docker logs --tail 4 driver-camera 2>&1 | grep -q "frontend has timed out"; then
            echo "$(date -Is) camera frontend timed out, restarting driver-camera" >> "$LOG"
            docker restart -t 3 driver-camera > /dev/null 2>&1
            last_restart=$now
        fi
    fi
    sleep 1
done
