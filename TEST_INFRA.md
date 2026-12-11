# Test Infrastructure Specification (TEST_INFRA.md)
**Project**: Manual Drone Teleoperation System (`manual_rpi`)  
**Scope**: End-to-End Opaque-Box Test Architecture & 4-Tier Test Matrix  
**Date**: 2026-10-27  
**Status**: Ready / Active  

---

## 1. Overview & Dual Track Testing Strategy

The Manual Drone Teleoperation System enables a ground operator with QGroundControl (QGC) active to pilot a PX4-powered drone (Cube Orange + Raspberry Pi 5 companion computer) using background NumPad and Function key shortcuts forwarded over a shared MAVLink telemetry radio link.

The test infrastructure is designed following the **Dual Track E2E Testing** architecture:
- **Decoupled Opaque-Box Validation**: The test harness communicates strictly through external protocols (MAVLink 2.0 packets over UDP and virtual serial PTY), without depending on private internal classes or non-public methods.
- **Progressive Testability & Zero Hardware Dependency**: Using high-fidelity simulators for the Cube Orange PX4 flight controller (`MockPX4`) and QGroundControl (`MockQGC`), full end-to-end flight sequences, failsafe watchdog triggers, dynamic stealth toggles, and radio saturation behaviors are verified in pure software in under 30 seconds.
- **4-Tier Structured Test Pyramid**:
  - **Tier 1: Feature Coverage** (>= 80 test cases across all 16 features): Every single system capability is tested in isolation against its baseline interface contract.
  - **Tier 2: Boundary & Corner Cases** (>= 80 test cases across all 16 features): Pathological rates, rolling sequence overflows, malformed packet fields, rapid key toggles, and link drops.
  - **Tier 3: Cross-Feature Interactions** (>= 16 test cases): Concurrent events such as stealth transitions during vertical climbs, deadman braking during rapid alternating nudges, emergency stop overrides during packet bursts, and serial port re-enumerations.
  - **Tier 4: Real-World Workload Scenarios** (>= 8 full mission workflows): Realistic multi-step flight missions representing live operator usage while QGC is actively focused.

---

## 2. Test Architecture & Simulated Topology

```
+---------------------------------------------------------------------------------------+
| TEST HARNESS (manual_rpi/tests/mock_harness.py)                                       |
|                                                                                       |
|  +--------------------+             MAVLink UDP (14550)            +---------------+  |
|  |      MockQGC       |<──────────────────────────────────────────>| MockPX4 (Cube)|  |
|  | - 1 Hz GCS HB      |                                            | - 1 Hz PX4 HB |  |
|  | - STATUSTEXT audit |                                            | - Setpoint Log|  |
|  | - Severity checker |                                            | - Mode Setter |  |
|  +--------------------+                                            +---------------+  |
|           ▲                                                                ▲          |
|           │ MAVLink UDP (14550)                                            │          |
|           ▼                                                                │          |
|  +--------------------+          Virtual Serial PTY (/dev/pts/*)           │          |
|  |   Teleop Sender    |────────────────────────────────────────────────────┘          |
|  |  (Laptop Service)  |          or Companion Receiver Bridge                         |
|  +--------------------+                                                               |
+---------------------------------------------------------------------------------------+
```

### 2.1 MockPX4 Flight Controller
- **Protocol**: MAVLink 2.0.
- **Transports**: UDP socket (ports 14550 / 14551 / 14540) or Bidirectional Virtual Serial PTY.
- **System / Component ID**: `source_system = 1`, `source_component = 1`.
- **Core Behaviors**:
  - Emits 1 Hz `HEARTBEAT` (`MAV_TYPE_QUADROTOR`, `MAV_AUTOPILOT_PX4`, `MAV_STATE_ACTIVE`).
  - Emits 10 Hz `LOCAL_POSITION_NED` (x, y, z, vx, vy, vz).
  - Handles `MAV_CMD_DO_SET_MODE` (cmd 176, mode 6 / Offboard) and replies with `COMMAND_ACK` (`MAV_RESULT_ACCEPTED`).
  - Intercepts and records all `SET_POSITION_TARGET_LOCAL_NED` (msg #84) messages, logging arrival timestamp, coordinate frame, type mask, positions `(x, y, z)`, velocities `(vx, vy, vz)`, and yaw rate.
  - Forwarding / Routing: Routes packets addressed to `target_component = 191` to the companion computer interface.

### 2.2 MockQGC Ground Station Listener
- **Protocol**: MAVLink 2.0 over UDP.
- **System / Component ID**: `source_system = 255`, `source_component = 190`.
- **Core Behaviors**:
  - Emits 1 Hz GCS `HEARTBEAT` (`MAV_TYPE_GCS`, `MAV_AUTOPILOT_INVALID`).
  - Intercepts and records all `STATUSTEXT` (msg #253) messages.
  - Audits logging contracts:
    - **Test Mode**: Asserts all received `STATUSTEXT` messages have `severity == 6` (`MAV_SEVERITY_INFO`). Flags any `severity <= 4` (Warning/Error/Alert) as contract violations that would cause QGC HUD banner popups.
    - **Stealth Mode**: Asserts total telemetry silence (0 `STATUSTEXT` messages received).
    - Verifies message string length is strictly `<= 50` characters null-terminated UTF-8.

### 2.3 Virtual Serial PTY Bridge
- Leverages Linux pseudo-terminal pairs (`pty.openpty()`, `os.ttyname`).
- Provides mock hardware `/dev/ttyACM0` endpoints for companion receiver auto-detection tests.
- Injects hardware disconnects, carrier losses, and read timeouts to test reconnect logic.

---

## 3. Test Tier Matrix & Specifications

| Tier | File Path | Focus | Target Count | Validation Technique |
|------|-----------|-------|--------------|----------------------|
| **Tier 1** | `manual_rpi/tests/test_tier1_features.py` | Feature Isolation & Baseline Contracts | >= 80 (>=5 per feature) | Single-input stimulus -> exact protocol response verification |
| **Tier 2** | `manual_rpi/tests/test_tier2_boundaries.py` | Edge Cases, Extremes & Saturation | >= 80 (>=5 per feature) | Extreme rates, 16-bit rollovers, empty/malformed packets, drops |
| **Tier 3** | `manual_rpi/tests/test_tier3_interactions.py` | Cross-Feature & Concurrent Events | >= 16 | Multi-threaded stimulus, state machine race conditions |
| **Tier 4** | `manual_rpi/tests/test_tier4_scenarios.py` | End-to-End Real-World Flight Missions | >= 8 | Complete mission workflows matching operator flight corridors |

### 3.1 Feature Breakdown (Tiers 1 & 2 Coverage)
1. **F1: Non-Root Background Keystroke Capture**: Focus-independent event intercept, non-root operation, keycode parsing.
2. **F2: 3-Tier NumLock Invariant Key Resolver**: NumLock ON/OFF parity, keysym translation, virtual keycode mapping, char fallback.
3. **F3: Spatial Flight Nudge Mappings**: Num 9 (Climb +0.5m), Num 7/3 (Descend -0.5m), Num 8/2 (Fwd/Back 1.0m), Num 4/6 (Left/Right 0.5m), Num 1/3 (Yaw +/-15°).
4. **F4: Laptop Compact F-Key Mappings**: F1..F4, F9..F11, PgUp, PgDn for keyboards without dedicated numeric pads.
5. **F5: Emergency Stop / Hover Braking**: Immediate velocity zeroing, position lock, zero-delay debounce override.
6. **F6: Debounce & Radio Rate Limiting**: 200ms debounce (5 Hz max), 50ms inter-key guard gap, radio buffer protection.
7. **F7: Shared MAVLink Telemetry Transport**: UDP port 14550 non-exclusive binding, simultaneous QGC telemetry passage.
8. **F8: MAVLink Packet Formatting & Heartbeat**: COMMAND_LONG #31010, target_sys=1, target_comp=191, sequence tagging, 1 Hz GCS heartbeat.
9. **F9: RPi5 Serial Auto-Detection & Routing**: Port enumeration (/dev/serial/by-id, /dev/ttyACM*, /dev/ttyUSB*), baud rate 115200, fallback.
10. **F10: PX4 Offboard Mode Setpoint Streaming**: 10-20 Hz setpoint continuity, MAV_FRAME_BODY_NED, coordinate frame masks.
11. **F11: Deadman Auto-Hover Braking Engine**: 20 Hz watchdog, 0.8s timeout (< 1.0s) auto-hover brake upon key cessation.
12. **F12: Test Mode Normal INFO Logging**: STATUSTEXT severity strictly 6 (INFO), RX log, execution log, length <= 50 bytes.
13. **F13: Stealth / Invisible Flight Mode**: Total suppression of STATUSTEXT to QGC, zero telemetry footprint.
14. **F14: Dynamic On-The-Fly Hotkey Toggle**: F5 / Backquote / Num / toggles logging state dynamically during active flight.
15. **F15: Mock PX4 & QGC Simulation Harness**: Fidelity, mode response, setpoint logging, virtual PTY emulation.
16. **F16: Full End-to-End Test Suite Pass**: Complete system pass rate, regression immunity, timing repeatability.

---

## 4. Test Execution & Verification

### 4.1 Running All Suites
```bash
.venv/bin/pytest -v manual_rpi/tests/
```

### 4.2 Running Specific Tiers
```bash
# Tier 1: Feature Isolation
.venv/bin/pytest -v manual_rpi/tests/test_tier1_features.py

# Tier 2: Boundary & Corner Cases
.venv/bin/pytest -v manual_rpi/tests/test_tier2_boundaries.py

# Tier 3: Cross-Feature Interactions
.venv/bin/pytest -v manual_rpi/tests/test_tier3_interactions.py

# Tier 4: Real-World Workload Scenarios
.venv/bin/pytest -v manual_rpi/tests/test_tier4_scenarios.py
```

### 4.3 Running with Performance & Timing Telemetry
```bash
.venv/bin/pytest -v -s --durations=10 manual_rpi/tests/
```
