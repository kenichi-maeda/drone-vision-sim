#!/bin/bash
# Full simulated mission with Madeleine's velocity hold:
# takeoff, hover, 360 search, face the target typed in the camera page, creep in,
# stop at the page's "close" box size, and land in front of it.
#
#   bash scripts/sim_mission.sh [robot] [monitor|mission]   # defaults: birdiedrone mission
#
# It copies packages/drone_vision into the virtual robot's ros2-mavros container
# and runs it there. Never use the real drone's name (birdie) here.
set -euo pipefail
ROBOT=${1:-birdiedrone}
MODE=${2:-mission}
[ "$ROBOT" = "birdie" ] && { echo "birdie is the real drone. Use the virtual robot's name."; exit 1; }
HERE=$(cd "$(dirname "$0")/.." && pwd)
V=dts-virtual-$ROBOT
docker inspect "$V" >/dev/null 2>&1 || { echo "$V is not running. Start it: dts duckiebot virtual start --no-pull $ROBOT"; exit 1; }

# macOS tar would add ._ metadata files; keep the archive to the package itself.
ARCHIVE=$(mktemp "${TMPDIR:-/tmp}/dv.XXXXXX")
trap 'rm -f "$ARCHIVE"' EXIT
COPYFILE_DISABLE=1 tar czf "$ARCHIVE" -C "$HERE/packages" --exclude=__pycache__ --exclude=test --exclude='._*' drone_vision
docker cp "$ARCHIVE" "$V":/tmp/dv.tgz
docker exec "$V" docker cp /tmp/dv.tgz ros2-mavros:/tmp/dv.tgz
docker exec "$V" docker exec ros2-mavros bash -lc 'rm -rf /tmp/dv && mkdir -p /tmp/dv && tar xzf /tmp/dv.tgz -C /tmp/dv'
echo "flight code copied into $V/ros2-mavros; starting: sim $MODE (Ctrl-C only while landed)"
exec docker exec -it "$V" docker exec -it -e VEHICLE_NAME="$ROBOT" -e ROS_DOMAIN_ID=42 ros2-mavros bash -lc \
  "source /opt/ros/jazzy/setup.bash && cd /tmp/dv/drone_vision && python3 -u -m drone_vision.velocity_hold.flight sim $MODE"
