# Test Suite Ready Certification (TEST_READY.md)
**Project**: Manual Drone Teleoperation System (`manual_rpi`)  
**Scope**: 4-Tier Opaque-Box End-to-End Test Suite  
**Date**: 2026-10-27  
**Status**: 100% PASS (188 / 188 Tests Passing)  

---

## 1. Executive Summary

The complete 4-Tier End-to-End Test Suite for the Manual Drone Teleoperation System (`manual_rpi`) is authored, verified, and certified ready. The test architecture implements a decoupled opaque-box validation methodology running against high-fidelity simulators for the Cube Orange flight controller (`MockPX4`), QGroundControl (`MockQGC`), and Linux pseudo-terminal pairs (`VirtualPTYBridge`).

All tests execute in pure software with zero hardware dependency in **~31 seconds** on the local Python virtual environment.

---

## 2. Test Execution Summary

| Test Tier | Source File | Features Covered | Target Count | Actual Count | Pass Rate | Execution Time |
|---|---|---|---|---|---|---|
| **Tier 1: Feature Coverage** | `manual_rpi/tests/test_tier1_features.py` | Features 1..16 (All) | >= 80 | **80** | **100% (80/80)** | ~9.7s |
| **Tier 2: Boundary & Corner Cases** | `manual_rpi/tests/test_tier2_boundaries.py` | Features 1..16 (All) | >= 80 | **80** | **100% (80/80)** | ~10.2s |
| **Tier 3: Cross-Feature Interactions** | `manual_rpi/tests/test_tier3_interactions.py` | Pairwise & State Races | >= 16 | **18** | **100% (18/18)** | ~6.6s |
| **Tier 4: Real-World Workload Scenarios** | `manual_rpi/tests/test_tier4_scenarios.py` | Full Flight Missions | >= 8 | **10** | **100% (10/10)** | ~5.3s |
| **TOTAL** | `manual_rpi/tests/` | **All 16 Features** | **>= 184** | **188** | **100% (188/188)** | **~31.5s** |

---

## 3. Verified Interface Contracts

### 3.1 MAVLink 2.0 Command Framing
- **Command**: `COMMAND_LONG` (msg #76) with `command = 31010` (`MAV_CMD_USER_1`).
- **Routing**: `target_system = 1` (Cube Orange), `target_component = 191` (`MAV_COMP_ID_ONBOARD_COMPUTER` / RPi5).
- **Parameters**: `param1` = Action ID (1..15), `param2` = Magnitude / Stealth flag, `param7` = 16-bit rolling sequence counter.
- **Heartbeats**:
  - GCS Heartbeat: 1 Hz (`sysid = 255, compid = 190`).
  - PX4 Autopilot Heartbeat: 1 Hz (`sysid = 1, compid = 1`, custom_mode = 6 Offboard).
  - Companion Heartbeat: 1 Hz (`sysid = 1, compid = 191`).

### 3.2 3-Tier NumLock Invariant Key Resolver
- **Tier 1 (Keysyms / VKs)**: Maps keysyms `0xFFB0..0xFFB9` (NumLock ON) and `0xFF95..0xFF9E` (NumLock OFF) identically to flight nudges. Windows/Evdev VKs `96..105` map with complete parity.
- **Tier 2 (Named Keys)**: `F1`..`F4`, `F8`..`F12`, `PageUp`, `PageDown`, `Space`, `Pause`, `Return`.
- **Tier 3 (Char Fallbacks)**: ASCII `'9'`, `'8'`, `'2'`, `'4'`, `'6'`, `'1'`, `'3'`, `'5'`, `' '`, `'`'`, `'/'`.

### 3.3 Flight Setpoints & FRD Coordinates
- **Message**: `SET_POSITION_TARGET_LOCAL_NED` (msg #84) streamed at 20 Hz.
- **Coordinate Frame**: `MAV_FRAME_BODY_NED` (8).
- **Type Masks**:
  - Velocity hold: `3527` (`0b0000_1111_1100_0111` - vx, vy, vz, yaw_rate active).
  - Position hold: `4088` (`0b0000_1111_1111_1000` - x, y, z active).
- **Step Sizes & Velocities**:
  - Climb (Num 9): +0.5m / -0.5 m/s Z (negative down).
  - Descend (Num 7): -0.5m / +0.5 m/s Z (positive down).
  - Forward / Backward (Num 8 / Num 2): +1.0m / -1.0m X.
  - Left / Right (Num 4 / Num 6): -0.5m / +0.5m Y.
  - Yaw (Num 1 / Num 3): +/-15 deg (+/-20 deg/s).

### 3.4 Deadman Watchdog & Rate Limiting
- **Deadman Auto-Hover**: 20 Hz watchdog triggers at `0.8s` (< 1.0s acceptance criterion) of silence on directional keys, immediately zeroing all velocity components to hover.
- **Debounce Rate Limiter**: Caps held repeated keys to 5 Hz (`0.20s`), enforces `0.05s` inter-key guard gap, and provides `0.0s` zero-delay override for Emergency Stop.

### 3.5 Dynamic Logging & Stealth Control
- **Test Mode**: Publishes `STATUSTEXT` exclusively as `MAV_SEVERITY_INFO` (severity = 6) with string lengths `<= 50` characters. Zero warning or error severities (prevents QGC HUD popup banners).
- **Stealth Mode**: Total telemetry silence to QGC (`0 STATUSTEXT` messages emitted) while flight setpoint streaming to PX4 continues unaffected.
- **Dynamic Toggle**: Hotkey toggle (`F5`, Keypad `'/'`, Backquote `'`'`) switches runtime mode on-the-fly without socket resets.

---

## 4. Test Runner Instructions

### 4.1 Run Complete 4-Tier Test Suite
```bash
.venv/bin/pytest -v --import-mode=importlib manual_rpi/tests/
```

### 4.2 Run Specific Tiers
```bash
# Tier 1: Feature Coverage (80 tests)
.venv/bin/pytest -v --import-mode=importlib manual_rpi/tests/test_tier1_features.py

# Tier 2: Boundary & Corner Cases (80 tests)
.venv/bin/pytest -v --import-mode=importlib manual_rpi/tests/test_tier2_boundaries.py

# Tier 3: Cross-Feature Interactions (18 tests)
.venv/bin/pytest -v --import-mode=importlib manual_rpi/tests/test_tier3_interactions.py

# Tier 4: Real-World Workload Scenarios (10 tests)
.venv/bin/pytest -v --import-mode=importlib manual_rpi/tests/test_tier4_scenarios.py
```

### 4.3 Run with Timing Benchmarking
```bash
.venv/bin/pytest -v --import-mode=importlib --durations=10 manual_rpi/tests/
```

---

## 5. Artifact Directory

- Test Specification: `TEST_INFRA.md`
- Test Ready Report: `TEST_READY.md`
- Mock Simulation Harness: `manual_rpi/tests/mock_harness.py`
- Tier 1 Suite: `manual_rpi/tests/test_tier1_features.py`
- Tier 2 Suite: `manual_rpi/tests/test_tier2_boundaries.py`
- Tier 3 Suite: `manual_rpi/tests/test_tier3_interactions.py`
- Tier 4 Suite: `manual_rpi/tests/test_tier4_scenarios.py`
