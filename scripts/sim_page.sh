#!/bin/bash
# Camera page for the simulated drone: http://127.0.0.1:8091/
# Type the object to fly to (rubber duck, stop sign, ...). The page publishes that
# object's box on /drone_vision/yolo_detection, which the sim mission flies to.
#
#   bash scripts/sim_page.sh [robot]          # default robot: birdiedrone
#
# Needs a Python environment with the page's packages (PAGE_PYTHON, default
# ~/drone-vision-page/bin/python) and yolo-dashboard/yoloe-11s-seg.pt.
# Setup: README, "Navigation demo (sim)".
set -euo pipefail
ROBOT=${1:-birdiedrone}
HERE=$(cd "$(dirname "$0")/.." && pwd)
PY=${PAGE_PYTHON:-$HOME/drone-vision-page/bin/python}

export DV_ROBOT="$ROBOT"
# The virtual robot publishes port 9001 on this machine. It is a gateway that routes by
# host name, so the page connects to 127.0.0.1:9001 and names the robot (<robot>.local).
# This works on a Mac (OrbStack or Docker Desktop) and inside the dev container alike.
export DV_BRIDGE=${DV_BRIDGE:-ws://127.0.0.1:9001}
export DV_BRIDGE_HOST=${DV_BRIDGE_HOST:-$ROBOT.local}
echo "rosbridge: $DV_BRIDGE (host $DV_BRIDGE_HOST)"
export DV_HEIGHT_TOPIC=${DV_HEIGHT_TOPIC:-/$ROBOT/bottom_tof_driver_node/range}
export DV_OBJECTS=${DV_OBJECTS:-rubber duck,stop sign,toy robot}
export DV_TARGET=${DV_TARGET:-rubber duck}
# Box height in px at which the drone stops and lands, per object (sim camera).
export DV_STOP_H=${DV_STOP_H:-rubber duck:40,stop sign:80,toy robot:180}
# The sim duckie is small: a lower YOLOE threshold still names it from about 1 m.
export DV_OPEN_CONF=${DV_OPEN_CONF:-0.12}
# The sim's frame stamps and this machine's clock are not compared: keep every frame.
export DV_MAX_FRAME_AGE_MS=${DV_MAX_FRAME_AGE_MS:-0}
# The detector shares the CPU with the simulator and PX4. Unbounded, PyTorch's thread
# pools took 6-7 cores and the physics fell to about 12 steps a second, too slow to take off.
# Fly to also arms the drone; the mission script waits for that (sim only).
export DV_ARM_ON_FLY=${DV_ARM_ON_FLY:-1}
export DV_DETECT_HZ=${DV_DETECT_HZ:-4}
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-2} MKL_NUM_THREADS=${MKL_NUM_THREADS:-2}
export OPENBLAS_NUM_THREADS=${OPENBLAS_NUM_THREADS:-2} TORCH_NUM_INTEROP_THREADS=1

[ -x "$PY" ] || { echo "no Python at $PY: set PAGE_PYTHON or make the environment (README, Navigation demo)"; exit 1; }
[ -f "$HERE/yolo-dashboard/yoloe-11s-seg.pt" ] || { echo "missing yolo-dashboard/yoloe-11s-seg.pt (README, Navigation demo)"; exit 1; }
cd "$HERE/yolo-dashboard"
exec nice -n 10 "$PY" server.py
