#!/bin/bash
# Navigation demo in the sim: the drone holds position with optical flow (velocity_hold),
# turns to find the object typed on the camera page, flies to it and lands in front of it.
#
#   bash scripts/sim_nav.sh start [map] [--web [floor]]   # engine, PX4, mission, relay, camera page
#   bash scripts/sim_nav.sh reset                         # drone back to the start, same map
#   bash scripts/sim_nav.sh stop
#
# Maps: sim_nav (Maddy's AprilTag carpet, default), sim_nav_floor (no tags),
# sim_nav_floor_robot (no tags, a Duckiebot where the duckie was, no stop sign).
# --web uses the browser renderer (needed for a custom floor photo, see custom_floor.sh)
# instead of the native renderer app. Then fly from the camera page: http://<host>:8091/
# Env: ROBOT (virtual robot name, default birdie), SIM_HOST (this machine's address for links).
set -euo pipefail
HERE=$(cd "$(dirname "$0")/.." && pwd)
ROBOT=${ROBOT:-birdie}
STATE=${SIM_NAV_STATE:-/tmp/sim_nav-$(id -un)}
HOST=${SIM_HOST:-$(hostname -I 2>/dev/null | awk '{print $1}')}
HOST=${HOST:-127.0.0.1}
mkdir -p "$STATE"

in_robot() { timeout 60 docker exec "dts-virtual-$ROBOT" docker exec "$@"; }
pipe_to_robot() { timeout 60 docker exec -i "dts-virtual-$ROBOT" docker exec -i ros2-mavros bash -c "$1"; }
kill_port() { local pid; pid=$(ss -ltnp 2>/dev/null | grep ":$1 " | grep -oE 'pid=[0-9]+' | head -1 | cut -d= -f2 || true); [ -z "$pid" ] || kill "$pid"; }
log() { echo "[$(date +%T)] $*"; }

stop_flight() {  # mission script, page relay, zero joystick inside the robot
  in_robot ros2-mavros bash -c 'for p in $(ps -eo pid,args | grep -E "[v]elocity_hold.flight|[s]im_page_relay|[m]anual_control" | awk "{print \$1}"); do kill $p; done; rm -f /tmp/nav.log /tmp/relay.log /tmp/joy.log' || true
}

stop_engine() {
  local pid; pid=$(cat "$STATE/engine.pid" 2>/dev/null || true)
  if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
    kill -INT "$pid"  # like Ctrl-C: dts stops the engine and closes the renderer window
    for _ in $(seq 1 45); do kill -0 "$pid" 2>/dev/null || break; sleep 2; done
  fi
  docker rm -f dts-matrix-engine >/dev/null 2>&1 || true
}

start_engine() {
  local map=$(cat "$STATE/map_dir") web=$(cat "$STATE/web") cmd
  if [ -n "$web" ]; then cmd=(dts matrix engine run --map "$map" --static-ports --no-pull -n 1)
  else cmd=(dts matrix run --standalone --no-pull --map "$map"); fi
  # Started from Python so a later kill -INT reaches dts (background jobs of a script ignore SIGINT).
  python3 -c 'import signal, subprocess, sys
p = subprocess.Popen(sys.argv[2:], stdout=open(sys.argv[1], "wb"), stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                     start_new_session=True, preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
print(p.pid)' "$STATE/engine.log" "${cmd[@]}" > "$STATE/engine.pid"
  for _ in $(seq 1 60); do
    [ "$(docker inspect dts-matrix-engine --format '{{.State.Health.Status}}' 2>/dev/null)" = healthy ] && break; sleep 3
  done
  [ "$(docker inspect dts-matrix-engine --format '{{.State.Health.Status}}' 2>/dev/null)" = healthy ] \
    || { log "engine did not start, see $STATE/engine.log"; exit 1; }
  log "engine up"
}

page_joined() {  # the browser renderer holds the engine's three websockets
  [ "$(ss -tn state established 2>/dev/null | grep -cE ':(7503|7504|7505)\s')" -ge 3 ]
}

engine_and_px4() {
  for attempt in 1 2 3; do
    stop_engine; start_engine
    [ -z "$(cat "$STATE/web")" ] && break
    for _ in $(seq 1 24); do page_joined && break; sleep 5; done
    page_joined && { log "renderer page joined"; break; }
    log "renderer page did not join (attempt $attempt)"
    [ "$attempt" = 3 ] && { log "reload the renderer page, wait until it has loaded, then run: $0 reset"; exit 1; }
  done
  timeout 90 dts matrix attach "$ROBOT" map_0/vehicle_0 >/dev/null 2>&1 || { log "attach failed"; exit 1; }
  for _ in 1 2 3; do
    timeout 90 docker exec "dts-virtual-$ROBOT" docker restart mavlink-proxy dt-px4 ros2-mavros >/dev/null
    for _ in $(seq 1 10); do
      timeout 20 docker exec "dts-virtual-$ROBOT" docker logs --since 45s dt-px4 2>&1 \
        | grep -qE 'Ready for takeoff|Simulator connected' && { log "PX4 up"; return; }
      sleep 3
    done
  done
  log "PX4 did not connect to the simulator"; exit 1
}

start_flight() {
  local gw ros='source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=42'
  stop_flight
  tar czf - -C "$HERE/packages" --exclude=__pycache__ --exclude=test drone_vision \
    | pipe_to_robot 'rm -rf /tmp/dv && mkdir -p /tmp/dv && tar xzf - -C /tmp/dv'
  pipe_to_robot 'cat > /tmp/sim_page_relay.py' < "$HERE/scripts/sim_page_relay.py"
  # The camera page as seen from inside the robot: this machine on the robot's network.
  gw=$(docker inspect "dts-virtual-$ROBOT" --format '{{range .NetworkSettings.Networks}}{{.Gateway}}{{end}}')
  # Zero sticks, as Mission Control would send; the mission script itself waits for Fly to.
  in_robot -d ros2-mavros bash -lc "$ros && ros2 topic pub -r 10 /mavros/manual_control/send mavros_msgs/msg/ManualControl '{x: 0.0, y: 0.0, z: 0.0, r: 0.0}' > /tmp/joy.log 2>&1"
  in_robot -d ros2-mavros bash -lc "$ros && cd /tmp/dv/drone_vision && VEHICLE_NAME=$ROBOT python3 -u -m drone_vision.velocity_hold.flight sim_nav fly > /tmp/nav.log 2>&1"
  in_robot -d ros2-mavros bash -lc "$ros && python3 -u /tmp/sim_page_relay.py http://$gw:8091 > /tmp/relay.log 2>&1"
  for _ in $(seq 1 20); do in_robot ros2-mavros grep -q "thrust_scaling set" /tmp/nav.log 2>/dev/null && break; sleep 2; done
  in_robot ros2-mavros grep -q "thrust_scaling set" /tmp/nav.log || { log "mission script did not start: docker exec dts-virtual-$ROBOT docker exec ros2-mavros cat /tmp/nav.log"; exit 1; }
  log "mission waiting for Fly to"
}

start_page() {  # camera page with the detector, on all interfaces so the relay in the robot reaches it
  curl -s -m 3 "http://127.0.0.1:8091/status" >/dev/null && return
  DV_HOST=0.0.0.0 nohup bash "$HERE/scripts/sim_page.sh" "$ROBOT" > "$STATE/page.log" 2>&1 &
  for _ in $(seq 1 60); do curl -s -m 3 "http://127.0.0.1:8091/status" | grep -q camera_fps && return; sleep 3; done
  log "camera page did not start, see $STATE/page.log"; exit 1
}

case ${1:-} in
  start)
    shift; name=${1:-sim_nav}; [[ $name == --* ]] && name=sim_nav || shift || true
    web=""; if [ "${1:-}" = --web ]; then web=${2:-none}; fi
    docker ps --format '{{.Names}}' | grep -q "^dts-virtual-$ROBOT$" \
      || { echo "virtual robot $ROBOT is not running (dts duckiebot virtual start $ROBOT)"; exit 1; }
    src=$name; [ -d "$src" ] || src=$HERE/maps/$name
    [ -d "$src" ] || { echo "no map $name"; exit 1; }
    # A map with only some files (sim_nav_floor*) takes the rest from sim_nav.
    rm -rf "$STATE/map"; cp -r "$HERE/maps/sim_nav" "$STATE/map"
    [ "$(realpath "$src")" != "$(realpath "$HERE/maps/sim_nav")" ] && cp -r "$src"/. "$STATE/map"/
    prev=$(cat "$STATE/web" 2>/dev/null || true)
    echo "$STATE/map" > "$STATE/map_dir"; echo "$web" > "$STATE/web"
    stop_flight; stop_engine
    if [ -n "$web" ] && [ "$web" = "$prev" ] && curl -s -m 3 -o /dev/null "http://127.0.0.1:8095/"; then
      log "renderer already serving floor $web: the open page joins the new engine"
    elif [ -n "$web" ]; then
      kill_port 8095; sleep 1
      nohup bash "$HERE/scripts/custom_floor.sh" serve 8095 > "$STATE/web.log" 2>&1 &
      sleep 2; n0=$(wc -l < "$STATE/web.log")
      link="http://$HOST:8095/?engine-hostname=$HOST&cameras-only=false&tutorial=false"
      [ "$web" != none ] && link="$link&floor=$web"
      log "open the renderer (add &token=<your token>/ at the end the first time) and leave it open:"
      echo "    $link"
      until tail -n +$((n0 + 1)) "$STATE/web.log" | grep -qE '\.data HTTP/1\.[01]" 200'; do sleep 3; done
      log "renderer loading; engine starts in 30 s"; sleep 30
    fi
    start_page; engine_and_px4; start_flight
    log "ready: open http://$HOST:8091/, type the object (rubber duck, toy robot) and press Fly to" ;;
  reset)
    [ -f "$STATE/map_dir" ] || { echo "nothing started yet: $0 start"; exit 1; }
    stop_flight; engine_and_px4; start_flight
    log "ready: Fly to on http://$HOST:8091/" ;;
  stop)
    stop_flight; stop_engine
    kill_port 8095; kill_port 8091  # renderer and camera page
    log "stopped (the virtual robot keeps running)" ;;
  *) sed -n 2,14p "$0"; exit 1 ;;
esac
