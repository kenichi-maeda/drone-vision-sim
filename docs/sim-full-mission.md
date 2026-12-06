# Full mission in simulation (`sim-full-mission` branch)

One simulated flight that puts the group's pieces together:

| Piece | From | Where in this branch |
| --- | --- | --- |
| Floor photo instead of grass | Ken, `control/velocity-hold` | `scripts/custom_floor.sh`, `assets/floor.jpeg` |
| Optical-flow velocity estimate and velocity-hold PID | Madeleine, `main` | `packages/drone_vision/drone_vision/velocity_hold/` |
| Hover, 360 search, face, approach, stop, land | Vishwa, `real-drone` (copied, not merged) | `DuckMission` in `velocity_hold/control.py` |
| Typed-target camera page | Vishwa, `real-drone` (copied, not merged) | `yolo-dashboard/server.py` |

`real-drone` is not changed by this branch. Its files were copied in and then adapted here.

## What the flight does

`python3 -m drone_vision.velocity_hold.flight sim mission` (started by `scripts/sim_mission.sh`):

1. `AUTO.TAKEOFF`; above 0.4 m it streams attitude setpoints and asks for `OFFBOARD`.
2. Holds 0.5 m with the sim altitude PID (`config/z_pid.yaml`) and holds position with
   Madeleine's velocity hold (camera flow over the floor, `config/velocity_pid.yaml`).
3. Once the height has settled, turns one full circle until the camera page locks the target.
4. Faces the target, then creeps toward it at 0.15 m/s while it stays centered.
5. When the page reports the target "close" (its box reaches the stop height), holds still
   for 1 s, then `AUTO.LAND`: it lands in front of the object where it stopped.
6. No target in a full circle, or the time limit: it lands where it is.

The camera page (`scripts/sim_page.sh`, `http://127.0.0.1:8091/`) chooses the target. Type an
object (`rubber duck`, `stop sign`, or any other name: YOLOE is open vocabulary, and a new name
is added to what it looks for) and press **Fly to**. Stop heights per object are in
`DV_STOP_H` in `scripts/sim_page.sh`. Detection is camera-only; nothing reads simulator poses.

## Run it

Run every command from the repo root, in a terminal on the machine that runs `dts`:

- **Mac:** the Mac's own Terminal, with OrbStack (or Docker Desktop) running and the `ente` `dts`.
  This is the setup the sim was developed on, and the fast one.
- **Windows:** inside the dev container (the workspace), not in PowerShell or plain WSL.

Use one terminal per long-running step. Use a virtual robot name, never `birdie` (that is the
real drone). Below it is `birdiedrone`; create it once with `dts duckiebot virtual create`
if `dts duckiebot virtual list` does not show one.

```bash
git fetch origin && git switch sim-full-mission
```

### One-time setup

**Camera page Python environment** (`~/drone-vision-page`; Python 3.10-3.12):

```bash
python3 -m venv ~/drone-vision-page
# Mac:
~/drone-vision-page/bin/pip install torch torchvision
# Linux / dev container (CPU wheels, avoids ~2 GB of CUDA libraries):
~/drone-vision-page/bin/pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
# both:
~/drone-vision-page/bin/pip install opencv-python-headless numpy ultralytics websocket-client \
    "git+https://github.com/ultralytics/CLIP.git"
```

**Detector weights** (not in git; about 27 MB and 572 MB, from Ultralytics' GitHub releases):

```bash
curl -fL -o yolo-dashboard/yoloe-11s-seg.pt \
  https://github.com/ultralytics/assets/releases/download/v8.3.0/yoloe-11s-seg.pt
mkdir -p ~/.cache/ultralytics-weights
curl -fL -o ~/.cache/ultralytics-weights/mobileclip_blt.ts \
  https://github.com/ultralytics/assets/releases/download/v8.3.0/mobileclip_blt.ts
~/drone-vision-page/bin/yolo settings weights_dir="$HOME/.cache/ultralytics-weights"
```

The last line keeps the 572 MB text model out of the repo: without it, YOLOE downloads it
into the folder the page runs from.

**Ken's floor** (builds `~/.duckietown/custom_floor/web/Build/floors/kenfloor.data`):

```bash
ls ~/.duckietown/duckiematrix/releases/          # which webgl release you have
export DUCKIEMATRIX_WEB=$HOME/.duckietown/duckiematrix/releases/v0.14.1-webgl/duckiematrix   # use yours
# x86 machines only (Windows dev container, Intel Mac); Apple-silicon Macs keep the default:
export CUSTOM_FLOOR_IMAGE=duckietown/dt-duckiematrix:ente-amd64
bash scripts/custom_floor.sh build assets/floor.jpeg 2.032 2.577 kenfloor
```

The webgl release appears after the first `dts matrix run --browser` (step 2 below).

### Each run

1. Virtual drone: `dts duckiebot virtual start --no-pull birdiedrone`
2. Engine and map: `dts matrix run --standalone --no-pull --browser --no-tutorial --map "$(pwd)/maps/tag_sandbox"`
   This opens a stock renderer (normal grass). Copy the `token=...` value from its address,
   then **close that tab**: run only one renderer.
3. Ken's floor renderer: `DUCKIEMATRIX_WEB=<as above> bash scripts/custom_floor.sh serve 8095`, then open
   `http://localhost:8095/?engine-hostname=localhost&cameras-only=false&tutorial=false&floor=kenfloor&token=<token>/`
   in Chrome. Keep the tab open and in front: it also draws the drone's camera.
   Windows dev container only: in VS Code's Ports panel, forward 7501-7505 if they are not forwarded.
4. Attach: `dts matrix attach birdiedrone map_0/vehicle_0`
5. Camera page: `bash scripts/sim_page.sh birdiedrone`, then open `http://127.0.0.1:8091/`.
   Type the target (default `rubber duck`) and press **Fly to**.
6. Check readiness (MAVROS `connected: true`, `armed: false`, `landed_state: 1`; the page shows
   a live camera):
   ```bash
   docker exec dts-virtual-birdiedrone docker exec ros2-mavros bash -lc \
     'source /environment.sh && timeout 8s ros2 topic echo /mavros/state --once && timeout 8s ros2 topic echo /mavros/extended_state --once'
   ```
7. Fly: `bash scripts/sim_mission.sh birdiedrone mission`. Its log prints each mission phase.
   `bash scripts/sim_mission.sh birdiedrone monitor` only measures flow and never flies.

If MAVROS has lost PX4 (`connected: false`), do not fly: re-attach (step 4) and run
`docker exec dts-virtual-birdiedrone docker restart mavlink-proxy dt-px4`.

## Sim speed

The mission's turn rate, settle time and stop time are in sim seconds, so a slow sim is
corrected for. MAVROS's link timeouts are in wall-clock seconds, though, and a very slow sim
loses PX4. Madeleine measured 0.25-0.45x real time. On a low-power laptop (i7-1255U, 8 GB for
Docker) the engine ran at 0.04x: MAVROS dropped PX4 during takeoff. Run it on a faster machine,
or free CPU and memory (Windows power mode "Best performance", close other apps). The camera
page caps its detector at 4 runs a second (`DV_DETECT_HZ`); without the cap PyTorch took 6-7
cores and slowed the physics further.

## Tests (no simulator needed)

```bash
PYTHONPATH=packages/drone_vision python3 -m pytest packages/drone_vision/test/test_control.py packages/drone_vision/test/test_flow.py packages/drone_vision/test/test_sim_clock.py
PYTHONPATH=packages/drone_vision python3 packages/drone_vision/test/test_flight_birdie.py   # includes the sim mission
python3 -m pytest yolo-dashboard/test_targets.py
```
