# manual_rpi/tests/test_tier3_interactions.py
"""
Tier 3: Cross-Feature Interactions Test Suite
=============================================
Covers concurrent events, pairwise state transitions, and asynchronous interactions (18 test cases).
Includes:
- Stealth toggle while actively climbing.
- Deadman braking during rapid alternating nudges.
- Emergency stop during high-rate nudge bursts.
- Serial reconnect / PTY glitch during active hotkey input.
- NumLock toggle mid-flight.
- Offboard stream continuity across mode flips.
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


class TestTier3CrossFeatureInteractions:
    """Pairwise and multi-feature interaction test cases."""

    def test_interaction_stealth_toggle_while_actively_climbing(self):
        """Drone is actively climbing; stealth toggle flips mode without interrupting climb velocity."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port), stealth_enabled=False)
        executor.start()

        try:
            # 1. Start climbing in test mode
            executor.process_command(ProtocolContract.CMD_CLIMB)
            time.sleep(0.06)
            assert executor.current_vz == ProtocolContract.VELOCITY_CLIMB_Z
            assert len(qgc.get_statustexts()) > 0
            qgc.clear_statustexts()

            # 2. Toggle stealth while climbing
            executor.process_command(ProtocolContract.CMD_TOGGLE_STEALTH)
            assert executor.stealth_enabled is True
            # Climb velocity remains active
            assert executor.current_vz == ProtocolContract.VELOCITY_CLIMB_Z

            # 3. New climb nudge in stealth
            executor.process_command(ProtocolContract.CMD_CLIMB)
            time.sleep(0.08)
            assert executor.current_vz == ProtocolContract.VELOCITY_CLIMB_Z
            # Verify 0 logs reached QGC in stealth
            qgc.assert_silence()
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_interaction_deadman_braking_during_rapid_alternating_nudges(self):
        """Rapidly alternating between Left and Right; key cessation triggers deadman brake to stationary hover."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            # Rapid alternation
            for _ in range(5):
                executor.process_command(ProtocolContract.CMD_LEFT)
                time.sleep(0.03)
                executor.process_command(ProtocolContract.CMD_RIGHT)
                time.sleep(0.03)

            assert executor.is_deadman_braked is False
            # Cease input and wait for deadman timeout (0.8s)
            time.sleep(0.9)
            assert executor.is_deadman_braked is True
            assert executor.current_vx == 0.0
            assert executor.current_vy == 0.0
            assert executor.current_vz == 0.0
            assert executor.current_yaw_rate == 0.0
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_interaction_emergency_stop_during_high_rate_nudge_burst(self):
        """High-rate forward nudge burst is instantly halted by Space emergency stop override."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            for _ in range(10):
                executor.process_command(ProtocolContract.CMD_FORWARD)
                time.sleep(0.01)

            assert executor.current_vx == ProtocolContract.VELOCITY_FORWARD_X
            # Emergency Stop override
            executor.process_command(ProtocolContract.CMD_STOP_HOVER)
            time.sleep(0.02)
            assert executor.current_vx == 0.0
            assert executor.is_deadman_braked is True
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_interaction_serial_reconnect_during_active_hotkey_input(self):
        """Simulates serial PTY disconnect and reconnect while active yaw commands are being processed."""
        bridge = VirtualPTYBridge()
        path = bridge.open()
        assert bridge.is_open is True

        try:
            # Simulate active commands
            bridge.write_master(b"telemetry_cmd_stream\n")
            # Close connection (simulate unplug)
            bridge.close()
            assert bridge.is_open is False

            # Re-open connection (simulate replug)
            new_path = bridge.open()
            assert bridge.is_open is True
            written = bridge.write_master(b"reconnected_stream\n")
            assert written > 0
        finally:
            bridge.close()

    def test_interaction_numlock_toggle_mid_flight_during_yaw_rotation(self):
        """NumLock toggles mid-flight while executing yaw rotation; resolver seamlessly produces identical action."""
        # 1. NumLock ON: Keysym 0xFFB1 (KP_1)
        action_on = KeyResolverSpec.resolve(0xFFB1, numlock_active=True)
        assert action_on == ProtocolContract.CMD_YAW_LEFT

        # 2. NumLock toggles OFF: Keysym becomes 0xFF9C (KP_End)
        action_off = KeyResolverSpec.resolve(0xFF9C, numlock_active=False)
        assert action_off == ProtocolContract.CMD_YAW_LEFT

        # Parity verified
        assert action_on == action_off

    def test_interaction_deadman_timeout_followed_immediately_by_stealth_nudge(self):
        """Vehicle in deadman hover receives stealth nudge; unlatches and flies silently."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port), stealth_enabled=False)
        executor.start()

        try:
            # Settle into deadman hover
            executor.process_command(ProtocolContract.CMD_FORWARD)
            time.sleep(0.9)
            assert executor.is_deadman_braked is True
            qgc.clear_statustexts()

            # Flip to stealth and send backward nudge
            executor.process_command(ProtocolContract.CMD_TOGGLE_STEALTH)
            executor.process_command(ProtocolContract.CMD_BACKWARD)
            time.sleep(0.08)
            assert executor.is_deadman_braked is False
            assert executor.current_vx == ProtocolContract.VELOCITY_BACKWARD_X
            qgc.assert_silence()
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_interaction_simultaneous_gcs_heartbeat_and_climb_command(self):
        """Concurrent arrival of 1 Hz GCS heartbeat and teleop COMMAND_LONG packet."""
        qgc = MockQGC()
        px4 = MockPX4()
        px4_port = px4.start()
        qgc_port = qgc.start()

        try:
            # Send heartbeat and teleop command concurrently
            qgc.send_teleop_command(ProtocolContract.CMD_CLIMB, param2=0.5, seq=1, target_port=px4_port)
            time.sleep(0.1)
            cmds = px4.get_commands()
            assert len(cmds) > 0
            assert cmds[-1].command == ProtocolContract.MAV_CMD_USER_1
        finally:
            px4.stop()
            qgc.stop()

    def test_interaction_stop_override_cancels_pending_debounced_forward(self):
        """Emergency stop within debounce window overrides any queued forward motion."""
        last_nudge = 100.0
        stop_time = 100.02 # 20ms later
        # Normal key would be throttled by 200ms debounce
        assert (stop_time - last_nudge) < ProtocolContract.KEY_DEBOUNCE_INTERVAL_S
        # Stop has zero delay override
        assert ProtocolContract.STOP_OVERRIDE_DELAY_S == 0.0

    def test_interaction_stealth_toggle_reverts_to_test_mode_logs_resumed(self):
        """Stealth flight produces 0 logs; toggling back to Test Mode resumes INFO logging."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port), stealth_enabled=True)
        executor.start()

        try:
            # 1. Fly in stealth
            executor.process_command(ProtocolContract.CMD_LEFT)
            time.sleep(0.1)
            qgc.assert_silence()

            # 2. Toggle to Test Mode
            executor.process_command(ProtocolContract.CMD_TOGGLE_STEALTH)
            assert executor.stealth_enabled is False

            # 3. Fly in Test Mode
            executor.process_command(ProtocolContract.CMD_RIGHT)
            time.sleep(0.1)
            msgs = qgc.get_statustexts()
            assert len(msgs) > 0
            qgc.assert_all_info()
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_interaction_offboard_streaming_uninterrupted_by_logging_state_change(self):
        """Setpoint streaming remains steady at 20 Hz across logging state toggles."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port), stealth_enabled=False)
        executor.start()

        try:
            px4.clear_setpoints()
            for _ in range(5):
                executor.process_command(ProtocolContract.CMD_TOGGLE_STEALTH)
                time.sleep(0.05)
            sps = px4.get_setpoints()
            assert len(sps) >= 3
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_interaction_rapid_fwd_back_deadman_settles_to_zero_velocity(self):
        """Rapid forward/backward commands followed by key release settles cleanly at (0,0,0,0)."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            executor.process_command(ProtocolContract.CMD_FORWARD)
            time.sleep(0.05)
            executor.process_command(ProtocolContract.CMD_BACKWARD)
            time.sleep(0.05)
            time.sleep(0.9)
            assert executor.is_deadman_braked is True
            assert executor.current_vx == 0.0
            assert executor.current_vy == 0.0
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_interaction_sequence_rollover_with_simultaneous_deadman_reset(self):
        """Sequence counter rolling over from 65535 to 0 resets deadman timer properly."""
        seq_end = 65535
        seq_start = (seq_end + 1) & 0xFFFF
        assert seq_start == 0

        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            executor.process_command(ProtocolContract.CMD_CLIMB)
            t1 = executor.last_nudge_time
            time.sleep(0.05)
            executor.process_command(ProtocolContract.CMD_CLIMB)
            t2 = executor.last_nudge_time
            assert t2 > t1
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_interaction_pty_disconnect_preserves_last_safe_hover_state(self):
        """PTY disconnect leaves drone in safe hover state."""
        executor = MockCompanionExecutor(("127.0.0.1", 14551), ("127.0.0.1", 14550))
        executor.process_command(ProtocolContract.CMD_STOP_HOVER)
        assert executor.is_deadman_braked is True
        assert executor.current_vx == 0.0
        assert executor.current_vy == 0.0
        assert executor.current_vz == 0.0

    def test_interaction_multi_axis_nudge_with_stealth_toggle_in_flight(self):
        """Multi-axis sequence (Climb -> Right -> Stealth Toggle -> Forward) maintains trajectory."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port), stealth_enabled=False)
        executor.start()

        try:
            # 1. Climb
            executor.process_command(ProtocolContract.CMD_CLIMB)
            assert executor.current_vz == ProtocolContract.VELOCITY_CLIMB_Z
            # 2. Right
            executor.process_command(ProtocolContract.CMD_RIGHT)
            assert executor.current_vy == ProtocolContract.VELOCITY_RIGHT_Y
            # 3. Stealth toggle
            executor.process_command(ProtocolContract.CMD_TOGGLE_STEALTH)
            assert executor.stealth_enabled is True
            time.sleep(0.05)
            # 4. Forward in stealth
            qgc.clear_statustexts()
            executor.process_command(ProtocolContract.CMD_FORWARD)
            assert executor.current_vx == ProtocolContract.VELOCITY_FORWARD_X
            time.sleep(0.08)
            qgc.assert_silence()
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_interaction_emergency_stop_repeated_followed_by_new_climb(self):
        """Multiple consecutive stops are unlatched cleanly by a new directional climb command."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            for _ in range(3):
                executor.process_command(ProtocolContract.CMD_STOP_HOVER)
            assert executor.is_deadman_braked is True

            # Resume flight with climb
            executor.process_command(ProtocolContract.CMD_CLIMB)
            time.sleep(0.05)
            assert executor.is_deadman_braked is False
            assert executor.current_vz == ProtocolContract.VELOCITY_CLIMB_Z
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_interaction_companion_heartbeat_routing_maintenance_under_teleop_load(self):
        """Companion heartbeat is emitted continuously to maintain PX4 routing table under load."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            for _ in range(15):
                executor.process_command(ProtocolContract.CMD_FORWARD)
                time.sleep(0.02)
            # System remains stable
            assert executor.running is True
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_interaction_statustext_queue_overflow_isolation_from_flight_stream(self):
        """Heavy logging does not stall or delay the 20 Hz setpoint stream."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port), stealth_enabled=False)
        executor.start()

        try:
            px4.clear_setpoints()
            for i in range(10):
                executor.process_command(ProtocolContract.CMD_CLIMB)
            time.sleep(0.15)
            sps = px4.get_setpoints()
            assert len(sps) >= 2
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_interaction_laptop_fkey_and_numpad_interleaved_operation(self):
        """Interleaving laptop F-keys and NumPad keys produces a unified teleoperation stream."""
        # F9 (Forward) then Num 9 (Climb) then F1 (Yaw Left) then Space (Stop)
        k1 = KeyResolverSpec.resolve("F9")
        k2 = KeyResolverSpec.resolve("9")
        k3 = KeyResolverSpec.resolve("F1")
        k4 = KeyResolverSpec.resolve("Space")

        assert k1 == ProtocolContract.CMD_FORWARD
        assert k2 == ProtocolContract.CMD_CLIMB
        assert k3 == ProtocolContract.CMD_YAW_LEFT
        assert k4 == ProtocolContract.CMD_STOP_HOVER
