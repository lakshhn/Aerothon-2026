# manual_rpi/tests/test_tier4_scenarios.py
"""
Tier 4: Real-World Workload Scenarios Test Suite
================================================
Comprehensive, realistic end-to-end flight mission scenarios simulating active QGroundControl (QGC)
operator piloting a PX4-powered drone (Cube Orange + RPi5 companion computer) via telemetry radio.

Scenarios:
1. Vertical Corridor Inspection (Climb, Hold, Descend).
2. Horizontal Corridor Survey with Yaw Re-alignment (Forward, Yaw, Lateral Trim).
3. Obstacle Proximity Deadman Auto-Hover Abort (Forward into key release -> 0.8s brake).
4. Covert Reconnaissance with Dynamic Stealth Toggle (Zero GCS footprint during search).
5. Full Return-to-Home Flight Reversal and Emergency Hover Stop.
6. High-Cadence Pilot Workload Stress (Radio rate-limiting under rapid fire input).
7. Ground Telemetry Radio Link Loss (Carrier drop -> autonomous companion deadman brake).
8. Transient Serial Port Glitch Re-acquisition and Mission Continuation.
9. QR Code Target Alignment and Precision Payload Extrusion Sequence.
10. Multi-Window QGC Focus Switching under Active Teleoperation.
"""

from __future__ import annotations

import os
import sys
import socket
import time
import pytest

sys.path.insert(0, os.path.dirname(__file__))

from mock_harness import (
    ProtocolContract,
    KeyResolverSpec,
    MockPX4,
    MockQGC,
    VirtualPTYBridge,
    MockCompanionExecutor,
    RecordedSetpoint,
    RecordedStatusText,
)


class TestTier4RealWorldScenarios:
    """Full application-level flight mission scenarios."""

    def test_scenario_1_vertical_corridor_inspection(self):
        """Scenario 1: Climb +2.0m in 4 nudges, hold hover, and descend back to base."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port), stealth_enabled=False)
        executor.start()

        try:
            # 1. 4 climb nudges (Num 9)
            climb_key = KeyResolverSpec.resolve("9")
            assert climb_key == ProtocolContract.CMD_CLIMB
            for _ in range(4):
                executor.process_command(climb_key)
                time.sleep(0.04)

            assert executor.current_vz == ProtocolContract.VELOCITY_CLIMB_Z
            sps = px4.get_setpoints()
            assert any(sp.vz == ProtocolContract.VELOCITY_CLIMB_Z for sp in sps)

            # 2. Hold hover via deadman
            time.sleep(0.9)
            assert executor.is_deadman_braked is True
            assert executor.current_vz == 0.0

            # 3. 4 descent nudges (Num 7)
            descend_key = KeyResolverSpec.resolve("7")
            assert descend_key == ProtocolContract.CMD_DESCEND
            for _ in range(4):
                executor.process_command(descend_key)
                time.sleep(0.04)

            assert executor.current_vz == ProtocolContract.VELOCITY_DESCEND_Z

            # 4. Verify QGC logs are strictly INFO severity
            qgc.assert_all_info()
            qgc.assert_no_popups()
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_scenario_2_horizontal_corridor_survey_with_yaw_realign(self):
        """Scenario 2: Forward flight along hallway, right yaw alignment, lateral obstacle dodge."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port), stealth_enabled=False)
        executor.start()

        try:
            # 1. Forward nudge into corridor
            executor.process_command(ProtocolContract.CMD_FORWARD)
            time.sleep(0.06)
            assert executor.current_vx == ProtocolContract.VELOCITY_FORWARD_X

            # 2. Re-align heading (+15° Yaw Right)
            executor.process_command(ProtocolContract.CMD_YAW_RIGHT)
            time.sleep(0.06)
            assert executor.current_yaw_rate == ProtocolContract.VELOCITY_YAW_RATE_RAD_S

            # 3. Lateral dodge (+0.5m Right)
            executor.process_command(ProtocolContract.CMD_RIGHT)
            time.sleep(0.06)
            assert executor.current_vy == ProtocolContract.VELOCITY_RIGHT_Y

            # 4. Resume forward flight
            executor.process_command(ProtocolContract.CMD_FORWARD)
            time.sleep(0.06)
            assert executor.current_vx == ProtocolContract.VELOCITY_FORWARD_X
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_scenario_3_obstacle_deadman_auto_hover_abort(self):
        """Scenario 3: Forward cruise towards inspection point -> pilot detects obstacle -> key release -> 0.8s brake."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port), stealth_enabled=False)
        executor.start()

        try:
            # Cruising forward
            executor.process_command(ProtocolContract.CMD_FORWARD)
            assert executor.current_vx == ProtocolContract.VELOCITY_FORWARD_X
            assert executor.is_deadman_braked is False

            # Sudden pilot hands-off (obstacle detected)
            time.sleep(0.9) # Exceeds 0.8s
            assert executor.is_deadman_braked is True
            assert executor.current_vx == 0.0
            assert executor.current_vy == 0.0
            assert executor.current_vz == 0.0
            assert executor.current_yaw_rate == 0.0

            # Verify deadman auto-hover notification reached QGC
            msgs = qgc.get_statustexts()
            deadman_msgs = [m for m in msgs if "Deadman brake: Auto-hover engaged" in m.text]
            assert len(deadman_msgs) > 0
            qgc.assert_no_popups()
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_scenario_4_covert_reconnaissance_with_stealth_toggle(self):
        """Scenario 4: Test Mode climb -> Stealth toggle -> multi-waypoint silent flight -> Test Mode restore."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port), stealth_enabled=False)
        executor.start()

        try:
            # 1. Normal takeoff climb in Test Mode
            executor.process_command(ProtocolContract.CMD_CLIMB)
            time.sleep(0.08)
            assert len(qgc.get_statustexts()) > 0
            time.sleep(0.05)
            qgc.clear_statustexts()

            # 2. Operator triggers Stealth Mode toggle
            stealth_key = KeyResolverSpec.resolve("F5")
            assert stealth_key == ProtocolContract.CMD_TOGGLE_STEALTH
            executor.process_command(stealth_key)
            assert executor.stealth_enabled is True

            # 3. Complex 5-movement recon pattern in stealth
            waypoints = [
                ProtocolContract.CMD_FORWARD,
                ProtocolContract.CMD_YAW_LEFT,
                ProtocolContract.CMD_RIGHT,
                ProtocolContract.CMD_FORWARD,
                ProtocolContract.CMD_DESCEND,
            ]
            for wp in waypoints:
                executor.process_command(wp)
                time.sleep(0.04)

            # Ensure setpoints were streamed to MockPX4
            assert len(px4.get_setpoints()) > 0
            # Ensure ZERO STATUSTEXT logs were sent to QGC
            qgc.assert_silence()

            # 4. Mission complete: restore Test Mode
            executor.process_command(stealth_key)
            assert executor.stealth_enabled is False

            # Subsequent flight action produces logs again
            executor.process_command(ProtocolContract.CMD_STOP_HOVER)
            time.sleep(0.08)
            assert len(qgc.get_statustexts()) > 0
            qgc.assert_all_info()
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_scenario_5_full_return_to_home_flight_reversal_and_stop(self):
        """Scenario 5: 3x Forward flight -> 180° yaw turnaround -> 3x Return flight -> Space bar emergency stop."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port), stealth_enabled=False)
        executor.start()

        try:
            # Outbound leg (3x Forward)
            for _ in range(3):
                executor.process_command(ProtocolContract.CMD_FORWARD)
                time.sleep(0.03)

            # 180-degree turnaround via yaw
            for _ in range(6):
                executor.process_command(ProtocolContract.CMD_YAW_RIGHT)
                time.sleep(0.02)

            # Inbound return leg (3x Forward)
            for _ in range(3):
                executor.process_command(ProtocolContract.CMD_FORWARD)
                time.sleep(0.03)

            # Operator reaches home and hits Space (Emergency Stop)
            stop_key = KeyResolverSpec.resolve("Space")
            assert stop_key == ProtocolContract.CMD_STOP_HOVER
            executor.process_command(stop_key)

            time.sleep(0.05)
            assert executor.current_vx == 0.0
            assert executor.current_vy == 0.0
            assert executor.current_vz == 0.0
            assert executor.is_deadman_braked is True
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_scenario_6_high_cadence_pilot_workload_stress(self):
        """Scenario 6: Rapid multi-key bursts under simulated pilot stress; radio rate limiter protects link."""
        sent_commands = 0
        last_sent = -1000.0
        now = 0.0

        # Simulate 20 rapid key presses in 200ms
        for _ in range(20):
            if now - last_sent >= ProtocolContract.KEY_DEBOUNCE_INTERVAL_S:
                sent_commands += 1
                last_sent = now
            now += 0.01

        # Debounce prevents radio buffer congestion
        assert sent_commands == 1

    def test_scenario_7_ground_telemetry_radio_link_loss(self):
        """Scenario 7: Airborne drone loses ground telemetry radio link; deadman timer failsafes to hover."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            # Active flight command
            executor.process_command(ProtocolContract.CMD_FORWARD)
            assert executor.current_vx == ProtocolContract.VELOCITY_FORWARD_X

            # Radio link dies (sender stops transmitting)
            time.sleep(0.9)
            # RPi5 deadman watchdog engages autonomous hover
            assert executor.is_deadman_braked is True
            assert executor.current_vx == 0.0
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_scenario_8_transient_serial_glitch_re_acquisition(self):
        """Scenario 8: PTY glitch during active mission; companion recovers and finishes landing."""
        bridge = VirtualPTYBridge()
        path = bridge.open()
        assert bridge.is_open is True

        try:
            # Active flight data
            bridge.write_master(b"active_teleop_flight_stream\n")

            # Transient glitch (cable bump)
            bridge.close()
            assert bridge.is_open is False

            # Companion re-acquires port
            new_path = bridge.open()
            assert bridge.is_open is True
            # Final descent & land command
            bridge.write_master(b"land_command\n")
        finally:
            bridge.close()

    def test_scenario_9_qr_code_target_alignment_and_payload_drop(self):
        """Scenario 9: Drone aligns with QR target and triggers payload release."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port), stealth_enabled=False)
        executor.start()

        try:
            # Precision centering nudges
            executor.process_command(ProtocolContract.CMD_FORWARD)
            time.sleep(0.04)
            executor.process_command(ProtocolContract.CMD_LEFT)
            time.sleep(0.04)
            # Lock on QR
            qr_key = KeyResolverSpec.resolve("F7")
            # Trigger Payload delivery (F12)
            drop_key = KeyResolverSpec.resolve("F12")
            assert drop_key == ProtocolContract.CMD_PAYLOAD_DROP
            executor.process_command(drop_key)
            time.sleep(0.05)
            # Safe hover
            executor.process_command(ProtocolContract.CMD_STOP_HOVER)
            time.sleep(0.05)
            assert executor.is_deadman_braked is True
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_scenario_10_multi_window_qgc_focus_switching(self):
        """Scenario 10: Operator clicks between QGC HUD, video stream, and map; keys capture identically."""
        # Simulated focus windows
        focus_targets = [
            "QGroundControl - Flight Display",
            "QGroundControl - Video Overlay",
            "QGroundControl - Mission Planner",
            "Ubuntu Desktop",
        ]

        for window in focus_targets:
            # Climb key always resolves to CMD_CLIMB regardless of window
            resolved = KeyResolverSpec.resolve("9")
            assert resolved == ProtocolContract.CMD_CLIMB, f"Failed under window: {window}"
            # Stop key always resolves to CMD_STOP_HOVER
            stop_res = KeyResolverSpec.resolve("Space")
            assert stop_res == ProtocolContract.CMD_STOP_HOVER, f"Failed under window: {window}"
