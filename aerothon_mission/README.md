# Aerothon 2026 — Autonomous SkyScan Mission (Phase 1)

Modular autonomy for the SkyScan mission in the PX4 SITL + Gazebo Harmonic arena.
Flight control is **MAVSDK-Python** (MAVLink UDP `:14540`); perception + the gimbal
talk **directly to Gazebo Transport** — a single `gz.transport13.Node` subscribes
`/arducam` (gz.msgs.Image) and `/drone/rangefinder` (gz.msgs.LaserScan) and publishes
the model servo (gz.msgs.Double). **No ROS in the loop.** The two halves share a
thread-safe blackboard, and a Viz thread shows the live windows continuously.

**Coordinate-free.** The script is handed exactly one thing about the arena — the
**delivery-zone corners** (plus the drone's own spawn origin). It *detects/derives*
everything else with the camera: the start QR, the entrance banner / corridor center,
the red zone, the delivery boards, and the exit banner. Nothing is flown to a
pre-known feature position. To keep it honest, `run_arena.sh` **randomizes the QR
boards every launch** (distinct values; the target board moves and shares the start
QR's value), so the autonomy can't memorize positions.

Phase 1 runs from takeoff through delivery and **lands on the green exit banner**.
The return-corridor traversal is Phase 2.

## Mission flow

| # | Phase | What happens |
|---|-------|--------------|
| 1 | `p1_takeoff_scan` | Arm, climb, gimbal **down**, immediately fly an expanding search from the takeoff spot while decoding in the background → **target id** (no hardcoded QR position, no long hover). |
| 2 | `p2_find_corridor` | Gimbal **down**, creep north, detect the green banner, visually center over it; the drone's own X is the **corridor center** (derived, not hardcoded). No yaw. |
| 3 | `p3_corridor` | Drop below 3 m on the detected centerline, fly north until the known `DELIVERY_Y_MIN`; forward rangefinder guard. |
| 4 | `p4_enter` | Step a few m into the delivery zone, climb straight to 10 m. |
| 5 | `p5_survey` | Gimbal **down**; plain boustrophedon over the delivery corners at one heading (smooth). Background pipelines: grayscale QR match (bbox + MATCH on the live window) + HSV red. **Red is detected and the current leg is rerouted around it** (no overflight). |
| 6 | `p6_deliver` | Center on the matched QR, descend to 5 m, simulate the pulley lower + release, climb to 10 m. |
| 7 | `p7_exit_land` | Sweep the delivery area looking **down** at a fixed heading (no sudden yaw, no stop-go); on the green exit banner, center over it and **land**. |

## Layout

```
aerothon_mission/
  config.py            # tunables ONLY: delivery corners + spawn origin + altitudes/speeds/FOV/HSV/gz/viz
  main.py              # wires gz I/O + Viz + MAVSDK + blackboard, runs the phase runner
  phases/
    runner.py          # State enum + Context + sequential runner (aborts -> safe land)
    p1_takeoff_scan.py … p7_exit_land.py   # one phase per file (coordinate-free)
  lib/
    flight.py          # MAVSDK wrapper + the ONLY world-ENU<->local-NED conversions; goto/aim/hold/slew_yaw/land
    camera.py          # Blackboard (frame/range/pose + discovered target/keep-outs/last-QR) + gz.transport GzIO
    perception.py      # QR (grayscale+CLAHE+pyzbar, nadir->world) · red (CLAHE-on-V) · green banner · Gimbal
    viz.py             # one-thread live windows: gray QR (TARGET/SEEN/MATCH + bbox) + persistent HSV (green|red)
    navigation.py      # survey planner · corridor traverse (detected center) · smooth nadir exit scout + land
tools/
  randomize_world.py   # SIM-SIDE: regenerate distinct QR textures + randomize board poses each launch
```

## Run

```bash
# Terminal 1 — sim (randomizes the QR boards, then launches Gazebo + PX4)
cd "/home/lakshay/Downloads/Aerothon 2026 autonomus/worldofgz"
./run_arena.sh                 # or: aerothon_sim

# Terminal 2 — autonomy (pure gz + MAVSDK, no ROS)
cd "/home/lakshay/Downloads/Aerothon 2026 autonomus/worldofgz"
# First time only:
#   sudo apt install libzbar0 python3-gz-transport13 python3-gz-msgs10
#   python3 -m pip install --user -r aerothon_mission/requirements.txt   # FULL opencv-python (GUI), mavsdk, pyzbar, qrcode
./aerothon_mission/run_mission.sh
```

`run_mission.sh` exports `PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python` (so the gz
message stubs and MAVSDK's protobuf coexist) and runs `python -m aerothon_mission.main`.
It does **not** source ROS. Add `AEROTHON_VIZ=0` to skip the live windows.

## Live windows

`gray` = grayscale+CLAHE QR window with a `TARGET / SEEN / MATCH` banner and a **bounding
box** around the detected QR. `HSV` = one persistent window whose content switches by
phase (green banner ↔ red zone). The Viz thread **pulls** the latest frame at
`VIZ_REFRESH_HZ` and renders downscaled overlays itself, so the feed stays smooth and
always-on regardless of how fast perception decodes.

## Key tunables (`config.py`)

- **Speeds / yaw**: `SPEED_CRUISE`/`SPEED_SURVEY` 3 m/s, `SPEED_CORRIDOR`/vertical 1 m/s;
  `MPC_ACC_HOR` 2 m/s² eases lateral accel; the mission flies one heading (north) so yaw
  is near-zero, and any needed turn is ramped via `slew_yaw` + a PX4 `YAW_RATE_MAX_DEG` cap.
- **Altitudes**: QR 5 m, corridor 2 m (ceiling 3 m), survey 10 m, delivery 5 m, scout 6 m.
- **Survey**: `SURVEY_SIDELAP` 0.30, strips along the long X axis at `SURVEY_HEADING_DEG`
  (north). Line spacing from the real footprint (`HFOV_RAD` 1.74, 1280×960). The red zone
  is **discovered in flight** and the affected leg is rerouted around the detected
  rectangle + `RED_CLEARANCE_M` 2.5 m.
- **Perception / viz**: `PERCEPTION_HZ` 5 (decode rate), `VIZ_ENABLED` (env `AEROTHON_VIZ`),
  `VIZ_MAX_W` 640, `VIZ_REFRESH_HZ` 15.

## Notes / hardware seams

- **Only coordinates**: `DELIVERY_*` (the corners the rules give) and `SPAWN_*` (the
  drone's own NED origin). Everything else is detected — there are no QR/banner/corridor/
  red coordinates in the package.
- **World randomization** lives in `tools/randomize_world.py` (sim-authoring only; writes
  nothing the mission reads). It renders distinct QR PNGs (`qrcode`, `cv2.QRCodeEncoder`
  fallback) and rewrites the delivery board `<pose>` entries each launch.
- **Gimbal is pitch-only**; sideways looks would need airframe yaw, which the mission
  avoids — the flat ground banners/boards are read from a nadir view instead.
- **Payload delivery** is simulated (no winch joint): a timed hover = cable pay-out, then
  a release log. Drive the real winch servo + ground-contact trigger in `p6_deliver`.
- **gz coexistence**: apt gz stubs are old-gencode (need pure-Python protobuf); MAVSDK
  needs modern protobuf. The package forces the pure-Python impl in `__init__.py`.
- **MAVSDK scheme**: defaults to `udpin://0.0.0.0:14540`, falls back to `udp://:14540`
  (`AEROTHON_MAVLINK_URL` to override).
