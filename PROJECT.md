# Project: Manual Drone Teleoperation System (manual_rpi)

## Architecture
The system provides robust, real-time manual teleoperation of a PX4-powered drone (Cube Orange + Raspberry Pi 5 companion computer) from a ground laptop running QGroundControl (QGC) without requiring window focus or root permissions, forwarding control over the shared telemetry radio link.

```
+-----------------------------------------------------------------------------------+
| GROUND STATION (Laptop)                                                           |
|                                                                                   |
|  [QGroundControl Window] (Actively Focused & Clicked)                             |
|          │                                                                        |
|  [Global Keystroke Listener] (pynput / X11 XRecord - Non-Root Background)         |
|          │ (NumPad / Function keys / Stealth toggle)                              |
|  [Key Resolver & Rate Limiter] (NumLock-invariant, 200ms debounce, 0ms stop)      |
|          │                                                                        |
|  [MAVLink Teleop Sender] (COMMAND_LONG #31010, target_sys=1, target_comp=191)     |
|          │                                                                        |
|          ├──> UDP (127.0.0.1:14550 - QGC MAVLink Forwarding) ──┐                  |
|          └──> Telemetry Radio Serial (/dev/ttyUSB0 @ 57600)   │                  |
+---------------------------------------------------------------│-------------------+
                                                                │ Telemetry Radio Link
                                                                ▼
+-----------------------------------------------------------------------------------+
| AIR VEHICLE                                                                       |
|                                                                                   |
|  [Cube Orange Flight Controller] (PX4 Autopilot)                                  |
|     - TELEM1: Telemetry Radio Receiver                                            |
|     - Internal MAVLink Router (routes target_comp=191 to USB /dev/ttyACM0)        |
|          │ USB CDC-ACM                                                            |
|          ▼                                                                        |
|  [Raspberry Pi 5 Companion Computer] (manual_rpi/receiver.py)                     |
|     - Auto-detects serial port (/dev/ttyACM0, CubeOrange by-id, or UDP)          |
|     - 1 Hz Heartbeat (sysid=1, compid=191) to maintain PX4 routing table          |
|     - Command Decoder (Translates action codes 1..15 to velocity setpoints)       |
|     - Deadman Watchdog (20 Hz timer, 0.8s timeout -> auto-hover braking)          |
|     - Setpoint Streamer (10-20 Hz SET_POSITION_TARGET_LOCAL_NED in body FRD)      |
|     - Dynamic Logging Controller:                                                 |
|         * Test Mode: STATUSTEXT MAV_SEVERITY_INFO (6) on RX & execution           |
|         * Stealth Mode: 0 STATUSTEXT messages emitted (zero GCS footprint)        |
|         * Hotkey Toggle: on-the-fly dynamic switching                             |
+-----------------------------------------------------------------------------------+
```

## Feature Inventory
| # | Feature | Description | Milestone | Source |
|---|---------|-------------|-----------|--------|
| 1 | Non-Root Background Keystroke Capture | Intercepts keystrokes globally on X11 via XRecord without root while QGC has focus | M2 | ORIGINAL_REQUEST §R1 |
| 2 | 3-Tier NumLock Invariant Key Resolver | Maps NumPad keys consistently regardless of NumLock state via keysyms, VK, and char | M2 | ORIGINAL_REQUEST §R1 |
| 3 | Spatial Flight Nudge Mappings | Num 9 (Climb +0.5m), Num 7/3 (Descend -0.5m), Num 8/2 (Fwd/Back 1.0m), Num 4/6 (Left/Right 0.5m), Num 1/3 (Yaw Left/Right 15°) | M1, M2 | ORIGINAL_REQUEST §R1 |
| 4 | Laptop Compact F-Key Mappings | F1..F4, F9..F11, PgUp, PgDn for laptops without physical numeric keypads | M1, M2 | ORIGINAL_REQUEST §R1 |
| 5 | Emergency Stop / Hover Braking | Num 5, Space, Pause, Num Enter command instant velocity zeroing with zero-delay debounce override | M1, M2, M3 | ORIGINAL_REQUEST §R1 |
| 6 | Debounce & Radio Rate Limiting | Throttles auto-repeat keypresses to 5 Hz (200ms) with 50ms inter-command guard gap | M2 | ORIGINAL_REQUEST §R1 |
| 7 | Shared MAVLink Telemetry Transport | Transmits over QGC MAVLink Forwarding UDP (14550) or direct serial without port locking | M2 | ORIGINAL_REQUEST §R1 |
| 8 | MAVLink Packet Formatting & Heartbeat | Encapsulates commands in COMMAND_LONG (cmd 31010, target_comp 191) + 1 Hz GCS Heartbeat | M1, M2 | ORIGINAL_REQUEST §R1 |
| 9 | RPi5 Serial Auto-Detection & Routing | Auto-probes /dev/serial/by-id/*CubeOrange*, /dev/ttyACM*, /dev/ttyUSB* with UDP fallback | M3 | ORIGINAL_REQUEST §R2 |
| 10 | PX4 Offboard Mode Setpoint Streaming | Streams SET_POSITION_TARGET_LOCAL_NED at 10-20 Hz in MAV_FRAME_BODY_NED to prevent failsafe | M3 | ORIGINAL_REQUEST §R2 |
| 11 | Deadman Auto-Hover Braking Engine | Asynchronous watchdog engages auto-hover within 0.8s (<1.0s) when directional keys stop | M3 | ORIGINAL_REQUEST §R2 |
| 12 | Test Mode Normal INFO Logging | Sends STATUSTEXT exclusively as MAV_SEVERITY_INFO (6) on RX and execution (no HUD popups) | M4 | ORIGINAL_REQUEST §R3 |
| 13 | Stealth / Invisible Flight Mode | Completely silences STATUSTEXT to QGC for zero telemetry footprint while flight continues | M4 | ORIGINAL_REQUEST §R3 |
| 14 | Dynamic On-The-Fly Hotkey Toggle | Dedicated hotkey (F5 / Backquote / Num /) flips between Test and Stealth modes dynamically | M2, M4 | ORIGINAL_REQUEST §R3 |
| 15 | Mock PX4 & QGC Simulation Harness | Comprehensive simulator running over UDP/PTY for automated verification without hardware | M5, Test Track | ORIGINAL_REQUEST §AC |
| 16 | Full End-to-End Test Suite Pass | 100% verification across Tiers 1-4 requirement-driven tests + Tier 5 adversarial hardening | M5, Test Track | ORIGINAL_REQUEST §AC |

## Milestones
| # | Name | Scope | Dependencies | Status |
|---|------|-------|-------------|--------|
| M1 | Core Protocol & Configuration | Shared constants, command IDs, key maps, debounce intervals, coordinate frames (`manual_rpi/config.py`) | none | DONE |
| M2 | Laptop Background Hotkey Teleop Sender | Non-root global keystroke interceptor, 3-tier keycode resolver, rate limiter, MAVLink COMMAND_LONG framing, GCS heartbeat, QGC UDP transport (`manual_rpi/teleop_sender.py`) | M1 | DONE |
| M3 | RPi5 Receiver & PX4 Flight Executor | USB serial auto-detect, compid 191 routing, 10-20 Hz offboard setpoint streamer, body NED nudges, 0.8s deadman auto-hover braking watchdog (`manual_rpi/flight_executor.py`, `manual_rpi/receiver.py`) | M1 | DONE |
| M4 | Dynamic Logging & Stealth Controller | Test Mode INFO-only STATUSTEXT logger, Stealth Mode total suppression, dynamic hotkey toggle integration, operational startup scripts (`manual_rpi/stealth_logging.py`, `run_sender.sh`, `run_receiver.sh`, `README.md`) | M2, M3 | IN_PROGRESS |
| M5 | System Integration & 100% E2E Pass | Pass 100% of E2E Test Suite (Tiers 1-4) published in TEST_READY.md, followed by Phase 2 Tier 5 adversarial coverage hardening | M4, TEST_READY.md | PLANNED |

## Interface Contracts
### Sender ↔ Receiver MAVLink Packet Contract
- **Protocol**: MAVLink 2.0 (`MAVLINK20=1`)
- **Primary Message**: `COMMAND_LONG` (msg #76)
  - `target_system`: 1 (Flight Controller / Cube Orange)
  - `target_component`: 191 (`MAV_COMP_ID_ONBOARD_COMPUTER` / RPi5)
  - `command`: 31010 (`MAV_CMD_USER_1`)
  - `confirmation`: 0
  - `param1`: Command Action ID (float: 1.0 .. 15.0)
    - 1.0: `CMD_FORWARD` (+1.0m)
    - 2.0: `CMD_BACKWARD` (-1.0m)
    - 3.0: `CMD_LEFT` (-0.5m)
    - 4.0: `CMD_RIGHT` (+0.5m)
    - 5.0: `CMD_CLIMB` (+0.5m)
    - 6.0: `CMD_DESCEND` (-0.5m)
    - 7.0: `CMD_YAW_LEFT` (-15 deg / -20 deg/s)
    - 8.0: `CMD_YAW_RIGHT` (+15 deg / +20 deg/s)
    - 9.0: `CMD_STOP_HOVER` (Emergency Stop / Zero velocity / Latch position)
    - 10.0: `CMD_SKIP_PHASE` (Mission phase advance flag)
    - 11.0: `CMD_PAYLOAD_DROP` (Servo actuation AUX9)
    - 12.0: `CMD_QR_LOCK` (QR align / center)
    - 15.0: `CMD_TOGGLE_STEALTH` (Dynamic stealth toggle)
  - `param2`: Magnitude / Step size or Stealth Flag (1.0 for stealth, 0.0 for test mode)
  - `param3` .. `param6`: 0.0 (Reserved)
  - `param7`: Rolling sequence number (16-bit integer converted to float) for packet deduplication
- **Secondary Diagnostic Message**: `NAMED_VALUE_INT` (msg #253)
  - `time_boot_ms`: Monotonic millisecond timestamp
  - `name`: `b"KEY_CMD\x00"`
  - `value`: Command Action ID (int)
- **GCS Heartbeat**: `HEARTBEAT` (msg #0) at 1 Hz
  - `type`: `MAV_TYPE_GCS` (6)
  - `autopilot`: `MAV_AUTOPILOT_INVALID` (8)
  - `source_system`: 255
  - `source_component`: 190

### Receiver ↔ PX4 Flight Controller Contract
- **Physical Link**: USB Serial (`/dev/ttyACM0` or auto-detected `/dev/serial/by-id/*CubeOrange*`) @ 115200 baud
- **Heartbeat**: 1 Hz `HEARTBEAT` with `source_system = 1`, `source_component = 191`
- **Flight Mode**: PX4 Offboard (`MAV_CMD_DO_SET_MODE` with `custom_mode = 6` / Offboard)
- **Flight Setpoints**: `SET_POSITION_TARGET_LOCAL_NED` (msg #84) streamed at 10–20 Hz
  - `coordinate_frame`: `MAV_FRAME_BODY_NED` (8)
  - `type_mask`:
    - Velocity hold: `0b0000_1111_1100_0111` (decimal 3527 - vx, vy, vz, yaw_rate enabled)
    - Position hold: `0b0000_1111_1111_1000` (decimal 4088 - x, y, z enabled)

### Receiver ↔ QGroundControl Logging Contract
- **Message**: `STATUSTEXT` (msg #253)
- **Test Mode**:
  - Emitted strictly with `severity = 6` (`MAV_SEVERITY_INFO`)
  - Receipt: `[RPi5 RX] Cmd: <NAME> (id=<ID>)`
  - Execution: `[RPi5->Cube] Executed: <NAME> (<DETAILS>)`
  - Max text length: <= 50 characters UTF-8 null-terminated
- **Stealth Mode**:
  - Zero `STATUSTEXT` packets emitted over MAVLink. Total telemetry silence to QGC.

## Code Layout
Target directory: `/home/lakshay/Downloads/aeroTHON final draft/manual_rpi/`
```
manual_rpi/
├── config.py              # Protocol definitions, key mappings, MAVLink constants, timeouts
├── teleop_sender.py       # Laptop background hotkey listener, rate limiter, MAVLink sender
├── flight_executor.py     # PX4 Offboard setpoint streamer, nudge translator, deadman brake
├── receiver.py            # RPi5 companion computer daemon, serial auto-detect, packet dispatcher
├── stealth_logging.py     # Dynamic Test Mode vs Stealth Mode STATUSTEXT manager
├── run_sender.sh          # One-click startup script for laptop GCS teleop
├── run_receiver.sh        # One-click startup script for RPi5 companion computer
├── README.md              # Operational handbook, hotkey cheat sheets, network topology
└── tests/
    ├── __init__.py
    ├── mock_harness.py    # Mock PX4 flight controller & mock QGC over UDP/PTY
    ├── test_sender.py     # Unit & contract tests for sender, key resolver, rate limiter
    ├── test_executor.py   # Unit & contract tests for flight executor & deadman watchdog
    ├── test_logging.py    # Unit & contract tests for dynamic stealth logging
    └── test_e2e_teleop.py # Full system end-to-end integration test suite
```
