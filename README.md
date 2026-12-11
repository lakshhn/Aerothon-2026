# AeroTHON 2026 — Autonomous Drone Simulation & Mission Stack

![Ubuntu 24.04 | 22.04](https://img.shields.io/badge/OS-Ubuntu%2024.04%20%7C%2022.04-orange?logo=ubuntu)
![Gazebo Harmonic](https://img.shields.io/badge/Simulation-Gazebo%20Harmonic%20%2F%20Garden-blue)
![ArduPilot SITL](https://img.shields.io/badge/Autopilot-ArduPilot%20Copter-red)
![NVIDIA dGPU](https://img.shields.io/badge/Acceleration-NVIDIA%20dGPU%20(RTX%203050)-green?logo=nvidia)
![MAVSDK](https://img.shields.io/badge/Control-MAVSDK%20Python-cyan)
![Python 3.10+](https://img.shields.io/badge/Python-3.10%20%7C%203.12-yellow?logo=python)

High-performance, fully autonomous quadrotor simulation, perception, and delivery pipeline developed for the **AeroTHON 2026** competition benchmark.

This repository is a self-contained, clean codebase containing the simulation arena, custom multi-sensor quadrotor model (with single-axis pitch gimbal, ArduCam, and 1D forward rangefinder), real-time multi-stage perception suite (YOLOv8 + pyzbar + OpenCV), and an 8-phase finite state machine (FSM) flight controller.

---

## 🌟 Key Features & Innovations

1. **Rock-Solid Closed-Loop Altitude Hold**:
   - Actively neutralizes aerodynamic lift deficits caused by yaw torque and pitch tilt.
   - Bounded by a strict $\pm 0.05\text{m}$ buffer (zero climbing, zero sagging).
   - **Phase 8 Periodic 5s Altitude Supervisor**: An autonomous watchdog runs every 5 seconds during the return corridor phase. If altitude deviates outside $[1.45\text{m}, 1.55\text{m}]$, it actively commands offboard setpoints to restore altitude to exactly $1.50\text{m}$.
2. **Autonomous Obstacle Evasion in 8 ft Corridor**:
   - Return corridor walls and obstacles are 8 ft tall ($2.4384\text{m}$). The drone flies locked at $1.50\text{m}$.
   - **Forward Trigger Lock**: Prevents sparse point-cloud false-clears by locking onto forward rangefinder hits.
   - **Bilateral Safe Lane Selection**: Penalizes the center zone ($[-0.60\text{m}, +0.60\text{m}]$); evaluates Left Bypass Lane ($-1.05\text{m}$) vs. Right Bypass Lane ($+1.05\text{m}$) to completely eliminate center collisions with island obstacles.
   - **Dynamic Collision Guard**: Real-time forward range check (`guard_distance=1.00m`) protects against unexpected obstacles during cruise and recentering.
3. **Multi-Stage Computer Vision**:
   - **YOLOv8 Object Detection**: PyTorch-accelerated bounding box detection of target QR boards.
   - **PyZBar & OpenCV Barcode Decoding**: Decodes target QR payload IDs at speed.
   - **Visual Servoing on Green Banner**: Real-time closed-loop gimbal pitch tracking ($0^\circ \to 90^\circ$ nadir) for precision touchdown landing.
4. **Direct IPC Architecture**:
   - Pure **Gazebo Transport** and **MAVSDK asyncio** architecture eliminates ROS 2 node overhead during core flight operations.

---

## 📁 Repository Structure

```
├── aerothon_mission/               # Autonomous mission stack & flight software
│   ├── config.py                   # Master flight configurations, altitudes, speeds & tolerances
│   ├── main.py                     # Mission orchestrator & blackboard initialization
│   ├── run_mission.sh              # Autonomy launch script with dGPU offload & process cleanup
│   ├── requirements.txt            # Python dependencies
│   ├── lib/                        # Core flight, vision & perception libraries
│   │   ├── flight.py               # FlightController with closed-loop altitude compensation (MAVSDK/ArduPilot)
│   │   ├── camera.py               # ArduCam & Gazebo Transport image/range subscriber
│   │   ├── perception.py           # Multi-pass QR decoding, YOLO inference & HSV color masking
│   │   ├── navigation.py           # Coordinate conversions (World ENU <-> Local NED)
│   │   ├── avoidance.py            # Vector field histogram & keep-out zones
│   │   ├── telemetry.py            # Flight telemetry streaming
│   │   └── viz.py                  # Live debug visualization overlay
│   ├── models/                     # Deep learning weights & model downloader
│   │   ├── qr_yolov8n.pt           # YOLOv8 nano QR detector weights
│   │   ├── YOLOV8s_Barcode_Detection.pt # Barcode detector weights
│   │   └── download_qr_model.py    # Model weight verification script
│   ├── nodes/                      # Real-time sensor streaming nodes
│   │   ├── lidar_node.py           # ZeroMQ LiDAR streaming daemon
│   │   └── vision_node.py          # Optical edge density histogram node
│   ├── phases/                     # 8-Phase Autonomous Mission Finite State Machine
│   │   ├── runner.py               # State enum & FSM phase dispatcher
│   │   ├── p1_takeoff_scan.py      # Phase 1: Takeoff to 2.5m, pitch down 35°, identify start QR
│   │   ├── p2_find_corridor.py     # Phase 2: Heading alignment & corridor entrance approach
│   │   ├── p3_corridor.py          # Phase 3: Entry corridor transit with strict lateral lock
│   │   ├── p4_enter.py             # Phase 4: Warehouse entry penetration
│   │   ├── p5_survey.py            # Phase 5: Lawnmower grid survey at 10m (2.4 m/s)
│   │   ├── p6_deliver.py           # Phase 6: Precision visual servoing descent & payload delivery
│   │   ├── p7_perimeter_scout.py   # Phase 7: Perimeter scout, 25 deg/s corners, descend to 1.50m
│   │   └── p8_exit_corridor.py     # Phase 8: 1.50m return corridor, obstacle avoidance & landing
│   ├── test_pattern_recognition.py # Unit tests for visual perception & QR recognition
│   └── test_phase8_exit.py         # Unit tests for Phase 8 obstacle clearance & altitude supervisor
├── config/
│   └── aerothon_ardupilot.parm     # ArduPilot SITL flight and motor parameters
├── models/                         # Gazebo SDF models
│   ├── aerothon_drone/             # Quadrotor with ArduCam, 1D rangefinder, gimbal servo & meshes
│   ├── qr_boards/                  # Ground QR target boards with high-res textures
│   └── world_structure/            # Arena structure, 8 ft corridor walls & 7 obstacle links
├── tools/
│   ├── randomize_world.py          # Procedural QR board placement randomizer
│   └── ground_failsafe_hotkey.py   # Ground failsafe hotkey daemon
├── world/
│   └── aerothon_arena.sdf          # Complete Gazebo arena world definition
├── payload_bridge.sh               # ROS 2 / Gazebo bridge for gimbal servo & rangefinder
├── qr_detection_rpi.py             # RPi 5 standalone barcode/QR detection utility
├── run_arena.sh                    # Main Gazebo Harmonic & ArduPilot SITL simulator launcher
├── set_camera_angle.sh             # Manual camera gimbal pitch utility (radians)
├── setup_ardupilot.sh              # One-click ArduPilot SITL build & dependency installer
└── .gitignore                      # Git ignore rules for clean version control
```

---

## ⚡ Quickstart & Installation

### 1. Prerequisites
- **Operating System**: Ubuntu 24.04 LTS or 22.04 LTS
- **Simulator**: Gazebo Harmonic (`gz-harmonic`) or Gazebo Garden
- **Autopilot**: ArduPilot Copter SITL (`ardupilot` repository) + `ardupilot_gazebo` plugin
- **GPU**: NVIDIA discrete GPU recommended (Intel/AMD integrated GPUs also supported)

To set up all dependencies, missing packages, and ArduPilot SITL plugins automatically:
```bash
./setup_ardupilot.sh
```

### 2. Python Environment Setup
Install the Python dependencies:
```bash
python3 -m pip install --user -r aerothon_mission/requirements.txt
```

---

## 🚀 How to Run the Simulation & Mission

### Step 1: Launch Gazebo Arena & ArduPilot SITL (Terminal 1)
In the repository root directory, run:
```bash
./run_arena.sh
```

**What this does:**
1. Randomizes target QR board locations via `tools/randomize_world.py`.
2. Starts Gazebo with `world/aerothon_arena.sdf` and the self-contained `aerothon_drone`.
3. Launches ArduPilot Copter SITL (`sim_vehicle.py`) in lockstep with Gazebo via `libArduPilotPlugin.so`.
4. Bridges MAVLink telemetry to `127.0.0.1:14540` (autonomy stack) and `127.0.0.1:14550` (QGC).
5. Initializes the payload bridge for gimbal servo control and LiDAR telemetry.
6. Enables NVIDIA dGPU offload automatically.

*Tip: For headless execution (faster, no GUI window):*
```bash
HEADLESS=1 ./run_arena.sh
```

---

### Step 2: Run the Autonomous Mission (Terminal 2)
In a second terminal, execute the mission script:
```bash
./aerothon_mission/run_mission.sh
```
*Or run directly via Python:*
```bash
source .venv/bin/activate
python3 -m aerothon_mission.main
```

**What this does:**
1. Verifies connectivity with PX4 via MAVSDK on port `14540`.
2. Automatically transitions through all **8 autonomous mission phases** from takeoff to final precision landing.

---

## 🔄 Autonomous Mission Phases (1 through 8)

| Phase | Name | Altitude | Key Functionality |
|---|---|---|---|
| **Phase 1** | Takeoff & Initial Scan | $2.5\text{m}$ | Climbs to $2.5\text{m}$, pitches camera down $35^\circ$, detects and decodes the initial start QR code to determine the target payload ID. |
| **Phase 2** | Corridor Acquisition | $2.5\text{m}$ | Slews heading to the entry tunnel and aligns the drone with the entry corridor centerline. |
| **Phase 3** | Entry Corridor Transit | $2.5\text{m}$ | Navigates through the entry corridor holding a strict lateral position with zero wall drift. |
| **Phase 4** | Warehouse Penetration | $2.5\text{m} \to 10\text{m}$ | Enters the main warehouse arena and climbs to the survey altitude of $10.0\text{m}$. |
| **Phase 5** | Autonomous Grid Survey | $10.0\text{m}$ | Executes an optimized lawnmower grid survey at $2.4\text{m/s}$ using YOLOv8 and pyzbar to locate the target QR board matching Phase 1. |
| **Phase 6** | Precision Payload Delivery | $10\text{m} \to 5\text{m}$ | Centers directly over the target board, pitches camera to $90^\circ$ nadir, descends to $5.0\text{m}$, aligns within $15\text{cm}$, and simulates payload delivery. |
| **Phase 7** | Perimeter Scouting | $5.0\text{m} \to 1.5\text{m}$ | Scouts the arena perimeter walls with outward-facing yaw ($25^\circ/\text{s}$ corner turns), locates the green banner, descends smoothly, and settles at $1.50\text{m}$ handover altitude. |
| **Phase 8** | Return Corridor & Avoidance | $1.50\text{m}$ | Traverses the $45\text{m}$ corridor with 8 ft obstacles. Employs active Stop-and-Yaw scanning, bilateral bypass selection, continuous $1.0\text{m}$ collision guard, and the 5-second periodic altitude supervisor ($\pm 0.05\text{m}$ buffer). Visually tracks the green exit banner and performs touchdown landing and disarm. |

---

## 🧪 Verification & Unit Testing

Verify all Phase 8 navigation, obstacle clearance, and altitude supervisor mechanics without running the full Gazebo simulator:

```bash
# Run Phase 8 Return Corridor & Altitude Supervisor Unit Tests
python3 -m unittest aerothon_mission/test_phase8_exit.py

# Run Computer Vision & Pattern Recognition Unit Tests
python3 -m unittest aerothon_mission/test_pattern_recognition.py
```

Expected output:
```text
..[ALTITUDE SUPERVISOR] 5s check: Altitude 1.30m is low (climbing to 1.50m)! Actively commanding offboard restore...
[ALTITUDE SUPERVISOR] 5s check: Altitude 1.80m is high (descending to 1.50m)! Actively commanding offboard restore...
..........
Ran 12 tests in 0.196s
OK
```

---

## ⚙️ Configuration & Tuning

All flight speeds, coordinate frames, tolerances, and camera settings are centralized in [`aerothon_mission/config.py`](aerothon_mission/config.py):

- `ALT_TAKEOFF`: Initial takeoff height ($2.5\text{m}$).
- `ALT_SURVEY`: Grid survey height ($10.0\text{m}$).
- `SPEED_SURVEY`: Survey cruise speed ($2.4\text{m/s}$).
- `ALT_POST_DELIVERY`: Scouting altitude after payload release ($5.0\text{m}$).
- `TARGET_ALTITUDE`: Corridor cruise & exit altitude ($1.50\text{m}$).
- `ALT_BUFFER_M`: Maximum allowed altitude drift ($\pm 0.05\text{m}$).
- `DRONE_RADIUS_M`: Physical drone radius with propellers ($0.40\text{m}$).
- `BUBBLE_RADIUS_M`: Total safety bubble radius ($0.50\text{m}$).

---

## 🛠️ Troubleshooting & Tips

- **Leftover Processes**: If `run_arena.sh` fails to start because a previous PX4/Gazebo instance is running:
  ```bash
  pkill -9 -f px4
  pkill -9 -f "gz sim"
  pkill -9 -f mavsdk_server
  ```
- **Permission Denied**: Ensure scripts are executable:
  ```bash
  chmod +x run_arena.sh aerothon_mission/run_mission.sh payload_bridge.sh set_camera_angle.sh
  ```
- **Gazebo Models Not Rendering**: Make sure `GZ_SIM_RESOURCE_PATH` includes the repository's `models` directory:
  ```bash
  export GZ_SIM_RESOURCE_PATH="$(pwd)/models:$HOME/PX4-Autopilot/Tools/simulation/gz/models"
  ```

---

## 🔒 Author & Licensing
Developed and engineered for the **AeroTHON 2026 Autonomous Drone Delivery Challenge**. All rights reserved.

