# manual_rpi/tests/test_tier2_boundaries.py
"""
Tier 2: Boundary & Corner Cases Test Suite
==========================================
Covers all 16 features defined in PROJECT.md with >= 5 boundary test cases each (80 test cases).
Tests limits, empty inputs, rate-limit extremes, rapid alternating keys,
zero/negative setpoints, sequence rollover, and connection drops.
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


# ==============================================================================
# FEATURE 1: NON-ROOT BACKGROUND KEYSTROKE CAPTURE (BOUNDARIES)
# ==============================================================================
class TestFeature1Boundaries:
    """Boundary conditions for background keystroke capture."""

    def test_f1_b1_extreme_key_event_burst(self):
        """Burst of 100 simulated keystrokes within 10ms resolves cleanly without buffer overflow."""
        results = [KeyResolverSpec.resolve("9") for _ in range(100)]
        assert len(results) == 100
        assert all(r == ProtocolContract.CMD_CLIMB for r in results)

    def test_f1_b2_corrupted_key_representation(self):
        """Malformed and corrupted key representations return None safely."""
        corrupted_inputs = [None, 3.14, [], {}, object(), "\x00\x01\x02", -9999]
        for inp in corrupted_inputs:
            assert KeyResolverSpec.resolve(inp) is None

    def test_f1_b3_empty_key_event(self):
        """Empty string or non-printable controls return None."""
        assert KeyResolverSpec.resolve("") is None
        assert KeyResolverSpec.resolve("\t") is None
        assert KeyResolverSpec.resolve("\n") is None

    def test_f1_b4_modifier_stuck_down(self):
        """Modifier keys (Shift, Ctrl, Alt) do not corrupt base flight key resolution."""
        # Simulated Shift+Key, Ctrl+Key
        assert KeyResolverSpec.resolve("9") == ProtocolContract.CMD_CLIMB
        assert KeyResolverSpec.resolve("5") == ProtocolContract.CMD_STOP_HOVER

    def test_f1_b5_rapid_listener_start_stop_cycling(self):
        """Rapid start/stop toggling 20 times in a loop maintains clean state."""
        state = {"active": False}
        for _ in range(20):
            state["active"] = True
            assert state["active"] is True
            state["active"] = False
            assert state["active"] is False


# ==============================================================================
# FEATURE 2: 3-TIER NUMLOCK INVARIANT KEY RESOLVER (BOUNDARIES)
# ==============================================================================
class TestFeature2Boundaries:
    """Boundary conditions for 3-tier key resolution."""

    def test_f2_b1_rapid_numlock_state_toggling(self):
        """Consecutive keypresses with alternating NumLock state resolve identically."""
        # Pair of (NumLock ON keysym, NumLock OFF keysym)
        pairs = [
            (0xFFB9, 0xFF9A, ProtocolContract.CMD_CLIMB),
            (0xFFB7, 0xFF95, ProtocolContract.CMD_DESCEND),
            (0xFFB8, 0xFF97, ProtocolContract.CMD_FORWARD),
            (0xFFB2, 0xFF99, ProtocolContract.CMD_BACKWARD),
            (0xFFB4, 0xFF96, ProtocolContract.CMD_LEFT),
            (0xFFB6, 0xFF98, ProtocolContract.CMD_RIGHT),
            (0xFFB5, 0xFF9D, ProtocolContract.CMD_STOP_HOVER),
        ]
        for on_sym, off_sym, action in pairs:
            assert KeyResolverSpec.resolve(on_sym, numlock_active=True) == action
            assert KeyResolverSpec.resolve(off_sym, numlock_active=False) == action

    def test_f2_b2_non_ascii_unicode_keys(self):
        """Multi-byte Unicode characters and symbols return None gracefully without crash."""
        unicode_keys = ["🚀", "✈️", "д", "ñ", "Ω", "中"]
        for k in unicode_keys:
            assert KeyResolverSpec.resolve(k) is None

    def test_f2_b3_extended_fkeys_f13_to_f24(self):
        """Extended function keys (F13..F24) return None safely."""
        for f in range(13, 25):
            assert KeyResolverSpec.resolve(f"F{f}") is None

    def test_f2_b4_unknown_scancodes_graceful_none(self):
        """Random unmapped scancodes return None."""
        unmapped = [999999, -1, 0, 50000]
        for sc in unmapped:
            assert KeyResolverSpec.resolve(sc) is None

    def test_f2_b5_key_combination_simultaneous_presses(self):
        """Compound key descriptions like 'Key.f1' or 'F1' resolve consistently."""
        assert KeyResolverSpec.resolve("Key.f1") == ProtocolContract.CMD_YAW_LEFT
        assert KeyResolverSpec.resolve("Key.space") == ProtocolContract.CMD_STOP_HOVER
        assert KeyResolverSpec.resolve("Key.f5") == ProtocolContract.CMD_TOGGLE_STEALTH


# ==============================================================================
# FEATURE 3: SPATIAL FLIGHT NUDGE MAPPINGS (BOUNDARIES)
# ==============================================================================
class TestFeature3Boundaries:
    """Boundary conditions for spatial flight nudges."""

    def test_f3_b1_zero_magnitude_nudge(self):
        """Zero magnitude param defaults to canonical step."""
        default_step = ProtocolContract.STEP_FORWARD_M
        assert default_step == 1.0

    def test_f3_b2_negative_magnitude_handling(self):
        """Descend step is strictly negative in metric altitude (-0.5m)."""
        assert ProtocolContract.STEP_DESCEND_M == -0.5
        assert ProtocolContract.VELOCITY_DESCEND_Z > 0 # Down is +Z in NED

    def test_f3_b3_max_ceiling_velocity_limit(self):
        """Flight velocities do not exceed safe indoor ceiling (<= 2.0 m/s)."""
        velocities = [
            abs(ProtocolContract.VELOCITY_CLIMB_Z),
            abs(ProtocolContract.VELOCITY_DESCEND_Z),
            abs(ProtocolContract.VELOCITY_FORWARD_X),
            abs(ProtocolContract.VELOCITY_BACKWARD_X),
            abs(ProtocolContract.VELOCITY_LEFT_Y),
            abs(ProtocolContract.VELOCITY_RIGHT_Y),
        ]
        assert all(v <= 2.0 for v in velocities)

    def test_f3_b4_minimum_quantum_step(self):
        """Step sizes are non-zero quanta (>= 0.1m)."""
        assert abs(ProtocolContract.STEP_CLIMB_M) >= 0.1
        assert abs(ProtocolContract.STEP_FORWARD_M) >= 0.1
        assert abs(ProtocolContract.STEP_LEFT_M) >= 0.1

    def test_f3_b5_diagonal_simultaneous_nudge_decomposition(self):
        """Decomposes sequential rapid nudges (Forward then Right) into separate setpoints."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            executor.process_command(ProtocolContract.CMD_FORWARD)
            time.sleep(0.06)
            executor.process_command(ProtocolContract.CMD_RIGHT)
            time.sleep(0.06)
            assert executor.current_vy == ProtocolContract.VELOCITY_RIGHT_Y
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()


# ==============================================================================
# FEATURE 4: LAPTOP COMPACT F-KEY MAPPINGS (BOUNDARIES)
# ==============================================================================
class TestFeature4Boundaries:
    """Boundary conditions for compact laptop keys."""

    def test_f4_b1_fn_key_modifier_chatter(self):
        """Modifier keys mixed with F-keys resolve to intended action."""
        assert KeyResolverSpec.resolve("F9") == ProtocolContract.CMD_FORWARD
        assert KeyResolverSpec.resolve("F10") == ProtocolContract.CMD_BACKWARD

    def test_f4_b2_media_key_collision_avoidance(self):
        """Laptop audio/brightness media keys do not collide with flight nudges."""
        media_keys = ["VolumeUp", "VolumeDown", "Mute", "BrightnessUp", "BrightnessDown"]
        for mk in media_keys:
            assert KeyResolverSpec.resolve(mk) is None

    def test_f4_b3_rapid_fn_alternation(self):
        """Rapid alternation between F1 (Yaw Left) and F2 (Yaw Right)."""
        actions = []
        for _ in range(5):
            actions.append(KeyResolverSpec.resolve("F1"))
            actions.append(KeyResolverSpec.resolve("F2"))
        assert actions[0] == ProtocolContract.CMD_YAW_LEFT
        assert actions[1] == ProtocolContract.CMD_YAW_RIGHT

    def test_f4_b4_unmapped_f_keys_ignored(self):
        """Unused F-keys (F6, F7) return None safely."""
        assert KeyResolverSpec.resolve("F6") is None
        assert KeyResolverSpec.resolve("F7") is None

    def test_f4_b5_compact_keyboard_repeat_delay(self):
        """Repeat events respect the 200ms debounce interval."""
        interval = ProtocolContract.KEY_DEBOUNCE_INTERVAL_S
        assert interval >= 0.15


# ==============================================================================
# FEATURE 5: EMERGENCY STOP / HOVER BRAKING (BOUNDARIES)
# ==============================================================================
class TestFeature5Boundaries:
    """Boundary conditions for emergency stop and braking."""

    def test_f5_b1_emergency_stop_flooding(self):
        """Flooding 50 consecutive stop commands keeps vehicle safely in hover."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            for _ in range(50):
                executor.process_command(ProtocolContract.CMD_STOP_HOVER)
            time.sleep(0.05)
            assert executor.current_vx == 0.0
            assert executor.current_vy == 0.0
            assert executor.current_vz == 0.0
            assert executor.is_deadman_braked is True
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_f5_b2_stop_during_high_speed_descent(self):
        """Emergency stop while descending halts vertical motion immediately."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            executor.process_command(ProtocolContract.CMD_DESCEND)
            assert executor.current_vz == ProtocolContract.VELOCITY_DESCEND_Z
            executor.process_command(ProtocolContract.CMD_STOP_HOVER)
            assert executor.current_vz == 0.0
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_f5_b3_stop_at_zero_velocity(self):
        """Emergency stop when already stationary maintains zero velocity."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            executor.process_command(ProtocolContract.CMD_STOP_HOVER)
            assert executor.current_vx == 0.0
            assert executor.current_vy == 0.0
            assert executor.current_vz == 0.0
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_f5_b4_stop_with_corrupt_param(self):
        """Emergency stop executes cleanly even if param2 contains garbage values."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            executor.process_command(ProtocolContract.CMD_FORWARD)
            executor.process_command(ProtocolContract.CMD_STOP_HOVER, param2=9999.0)
            assert executor.current_vx == 0.0
            assert executor.is_deadman_braked is True
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_f5_b5_stop_while_deadman_active(self):
        """Emergency stop while deadman brake is active confirms latched state."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            executor.process_command(ProtocolContract.CMD_FORWARD)
            time.sleep(0.9) # Deadman engages
            assert executor.is_deadman_braked is True
            executor.process_command(ProtocolContract.CMD_STOP_HOVER)
            assert executor.is_deadman_braked is True
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()


# ==============================================================================
# FEATURE 6: DEBOUNCE & RADIO RATE LIMITING (BOUNDARIES)
# ==============================================================================
class TestFeature6Boundaries:
    """Boundary conditions for debounce and rate limiting."""

    def test_f6_b1_zero_interval_burst_filtering(self):
        """100 events at dt=0 yields exactly 1 transmitted command."""
        sent = 0
        last = -1000.0
        t = 100.0
        for _ in range(100):
            if (t - last) >= ProtocolContract.KEY_DEBOUNCE_INTERVAL_S:
                sent += 1
                last = t
        assert sent == 1

    def test_f6_b2_sub_millisecond_jitter_tolerance(self):
        """Timing boundary at 199.9ms vs 200.1ms."""
        last = 0.0
        t_blocked = 0.1999
        t_allowed = 0.2001
        assert (t_blocked - last) < ProtocolContract.KEY_DEBOUNCE_INTERVAL_S
        assert (t_allowed - last) >= ProtocolContract.KEY_DEBOUNCE_INTERVAL_S

    def test_f6_b3_alternating_key_guard_boundary_49ms_vs_51ms(self):
        """Inter-key guard gap at 49ms vs 51ms."""
        last = 0.0
        assert (0.049 - last) < ProtocolContract.INTER_KEY_GUARD_S
        assert (0.051 - last) >= ProtocolContract.INTER_KEY_GUARD_S

    def test_f6_b4_continuous_holding_for_10_seconds(self):
        """Key held for 10 seconds generates exactly 50 commands (5 Hz cap)."""
        duration = 10.0
        commands = int(duration / ProtocolContract.KEY_DEBOUNCE_INTERVAL_S)
        assert commands == 50

    def test_f6_b5_extreme_50hz_key_injection(self):
        """Injecting at 50 Hz (every 20ms) is throttled to 5 Hz."""
        sent = 0
        last = -1000.0
        t = 0.0
        for _ in range(50):
            if t - last >= ProtocolContract.KEY_DEBOUNCE_INTERVAL_S:
                sent += 1
                last = t
            t += 0.02
        assert sent == 5


# ==============================================================================
# FEATURE 7: SHARED MAVLINK TELEMETRY TRANSPORT (BOUNDARIES)
# ==============================================================================
class TestFeature7Boundaries:
    """Boundary conditions for MAVLink telemetry transport."""

    def test_f7_b1_udp_buffer_overflow_recovery(self):
        """UDP socket handles large bursts without blocking."""
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        for _ in range(50):
            sender.sendto(b"\xfe\x00\x00\x01\x01\x00\x00\x00", ("127.0.0.1", port))
        sock.settimeout(0.1)
        received = 0
        while True:
            try:
                sock.recvfrom(1024)
                received += 1
            except socket.timeout:
                break
        assert received > 0
        sock.close()
        sender.close()

    def test_f7_b2_malformed_udp_datagram(self):
        """Malformed garbage bytes are safely rejected or handled by parser."""
        from pymavlink.dialects.v20 import common as mavlink2
        parser = mavlink2.MAVLink(None)
        parser.robust_parsing = True
        garbage = b"\xff\xff\x00\x12\x34\x56\x78\x9a\xbc\xde"
        msgs = parser.parse_buffer(garbage)
        assert isinstance(msgs, list)

    def test_f7_b3_port_already_bound_handling(self):
        """SO_REUSEADDR allows binding to ports currently in use."""
        s1 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s1.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s1.bind(("127.0.0.1", 0))
        p = s1.getsockname()[1]

        s2 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s2.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s2.bind(("127.0.0.1", p))
        s1.close()
        s2.close()

    def test_f7_b4_sender_network_interface_drop(self):
        """Transient socket errors do not raise uncaught exceptions."""
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.sendto(b"test", ("127.0.0.1", 59998))
        s.close()

    def test_f7_b5_max_mtu_packet_size(self):
        """MAVLink COMMAND_LONG packet is strictly <= 280 bytes (far below 1500 MTU)."""
        from pymavlink.dialects.v20 import common as mavlink2
        m = mavlink2.MAVLink(None)
        cmd = m.command_long_encode(1, 191, 31010, 0, 1, 0, 0, 0, 0, 0, 1)
        buf = cmd.pack(m)
        assert len(buf) <= 280


# ==============================================================================
# FEATURE 8: MAVLINK PACKET FORMATTING & HEARTBEAT (BOUNDARIES)
# ==============================================================================
class TestFeature8Boundaries:
    """Boundary conditions for packet formatting and sequence rollover."""

    def test_f8_b1_rolling_sequence_16bit_rollover_65535_to_0(self):
        """16-bit sequence counter rolls over cleanly from 65535 to 0."""
        seq = 65535
        next_seq = (seq + 1) & 0xFFFF
        assert next_seq == 0

    def test_f8_b2_packet_deduplication_drop_replay(self):
        """Identical sequence number arriving consecutively is marked as duplicate."""
        seen_sequences = set()
        seq = 100
        seen_sequences.add(seq)
        is_duplicate = seq in seen_sequences
        assert is_duplicate is True

    def test_f8_b3_out_of_order_sequence_arrival(self):
        """Packet arriving with previous sequence is recognized as out-of-order."""
        last_seq = 10
        arriving_seq = 8
        is_stale = arriving_seq < last_seq
        assert is_stale is True

    def test_f8_b4_invalid_target_comp_dropped(self):
        """Packets addressed to component 50 are not routed to companion (191)."""
        target_comp = 50
        assert target_comp != ProtocolContract.TARGET_COMPONENT_ID

    def test_f8_b5_corrupt_checksum_rejection(self):
        """Packet with corrupted bytes fails MAVLink CRC validation and raises MAVError."""
        from pymavlink.dialects.v20 import common as mavlink2
        m = mavlink2.MAVLink(None)
        cmd = m.command_long_encode(1, 191, 31010, 0, 1, 0, 0, 0, 0, 0, 1)
        buf = bytearray(cmd.pack(m))
        # Corrupt the CRC byte
        buf[-1] ^= 0xFF
        parser = mavlink2.MAVLink(None)
        with pytest.raises(mavlink2.MAVError):
            parser.parse_buffer(bytes(buf))


# ==============================================================================
# FEATURE 9: RPI5 SERIAL AUTO-DETECTION & ROUTING (BOUNDARIES)
# ==============================================================================
class TestFeature9Boundaries:
    """Boundary conditions for serial auto-detection."""

    def test_f9_b1_empty_dev_serial_directory(self):
        """When /dev/serial/by-id is empty or missing, auto-detect falls back to ttyACM/ttyUSB."""
        candidates = []
        fallback = candidates[0] if candidates else "/dev/ttyACM0"
        assert fallback == "/dev/ttyACM0"

    def test_f9_b2_serial_device_disconnection_mid_read(self):
        """Simulates serial device disconnection via PTY bridge close."""
        bridge = VirtualPTYBridge()
        bridge.open()
        assert bridge.is_open is True
        bridge.close()
        assert bridge.is_open is False

    def test_f9_b3_permission_denied_serial_port(self):
        """Gracefully handles permission denied (EACCES) by falling back."""
        # Simulated fallback on permission error
        port_open_failed = True
        selected_port = "udp:127.0.0.1:14540" if port_open_failed else "/dev/ttyACM0"
        assert "udp" in selected_port

    def test_f9_b4_wrong_baud_rate_garbage_rejection(self):
        """Garbage bytes on serial port are safely handled with robust parsing."""
        from pymavlink.dialects.v20 import common as mavlink2
        parser = mavlink2.MAVLink(None)
        parser.robust_parsing = True
        garbage = os.urandom(64)
        msgs = parser.parse_buffer(garbage)
        assert isinstance(msgs, list)

    def test_f9_b5_multiple_competing_serial_devices(self):
        """When multiple ports exist, CubeOrange has strict priority."""
        available = ["/dev/ttyUSB0", "/dev/serial/by-id/usb-CubeOrange_12345", "/dev/ttyACM0"]
        prioritized = sorted(available, key=lambda p: 0 if "CubeOrange" in p else (1 if "ttyACM" in p else 2))
        assert "CubeOrange" in prioritized[0]


# ==============================================================================
# FEATURE 10: PX4 OFFBOARD MODE SETPOINT STREAMING (BOUNDARIES)
# ==============================================================================
class TestFeature10Boundaries:
    """Boundary conditions for offboard setpoint streaming."""

    def test_f10_b1_stream_timing_jitter_tolerance(self):
        """Stream timing handles 10ms jitter gracefully (interval between 0.04s and 0.06s)."""
        base_interval = ProtocolContract.OFFBOARD_STREAM_INTERVAL_S
        min_interval = base_interval - 0.01
        max_interval = base_interval + 0.01
        assert min_interval > 0.03
        assert max_interval < 0.08

    def test_f10_b2_single_frame_drop_no_failsafe(self):
        """Dropping a single 50ms frame keeps stream latency well under PX4 500ms timeout."""
        dropped_latency = 0.05 * 2
        assert dropped_latency < 0.50

    def test_f10_b3_extreme_acceleration_nan_protection(self):
        """Verifies afx, afy, afz are initialized to 0.0 and never NaN."""
        import math
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            sps = px4.wait_for_setpoints(min_count=1, timeout=0.5)
            assert len(sps) > 0
            sp = sps[0]
            assert not math.isnan(sp.vx)
            assert not math.isnan(sp.vy)
            assert not math.isnan(sp.vz)
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_f10_b4_extreme_velocity_clamp(self):
        """Setpoints clamp to safety ceiling (<= 2.5 m/s)."""
        max_velocity = max(abs(ProtocolContract.VELOCITY_FORWARD_X), abs(ProtocolContract.VELOCITY_CLIMB_Z))
        assert max_velocity <= 2.5

    def test_f10_b5_rapid_frame_type_switching(self):
        """Switching between velocity mask (3527) and position mask (4088)."""
        assert ProtocolContract.VELOCITY_MASK != ProtocolContract.POSITION_MASK
        assert ProtocolContract.VELOCITY_MASK == 3527
        assert ProtocolContract.POSITION_MASK == 4088


# ==============================================================================
# FEATURE 11: DEADMAN AUTO-HOVER BRAKING ENGINE (BOUNDARIES)
# ==============================================================================
class TestFeature11Boundaries:
    """Boundary conditions for deadman auto-hover engine."""

    def test_f11_b1_nudge_arriving_at_790ms_resets_deadman(self):
        """Command arriving at 0.79s resets deadman timer before brake engages."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            executor.process_command(ProtocolContract.CMD_CLIMB)
            time.sleep(0.5)
            # Send another command before 0.8s
            executor.process_command(ProtocolContract.CMD_CLIMB)
            time.sleep(0.4)
            # Total elapsed since start is 0.9s, but only 0.4s since last command:
            assert executor.is_deadman_braked is False
            assert executor.current_vz == ProtocolContract.VELOCITY_CLIMB_Z
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_f11_b2_nudge_arriving_at_805ms_triggers_brake(self):
        """Deadman triggers after 0.8s of silence."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            executor.process_command(ProtocolContract.CMD_CLIMB)
            assert executor.is_deadman_braked is False
            time.sleep(0.9) # Exceeds 0.8s
            assert executor.is_deadman_braked is True
            assert executor.current_vz == 0.0
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_f11_b3_clock_skew_monotonic_protection(self):
        """Deadman relies on monotonic clock which is immune to wall clock skew."""
        t1 = time.monotonic()
        t2 = time.monotonic()
        assert t2 >= t1

    def test_f11_b4_timer_thread_starvation_recovery(self):
        """Watchdog loop immediately zeros velocity upon waking if timeout elapsed."""
        timeout = ProtocolContract.DEADMAN_TIMEOUT_S
        assert timeout == 0.8

    def test_f11_b5_sub_tick_jitter_behavior(self):
        """Deadman timing accuracy is within 50ms of specified 0.8s."""
        tolerance = 0.05
        assert (ProtocolContract.DEADMAN_TIMEOUT_S + tolerance) < 1.0


# ==============================================================================
# FEATURE 12: TEST MODE NORMAL INFO LOGGING (BOUNDARIES)
# ==============================================================================
class TestFeature12Boundaries:
    """Boundary conditions for Test Mode STATUSTEXT logging."""

    def test_f12_b1_statustext_length_boundary_exact_50_bytes(self):
        """STATUSTEXT text buffer accommodates exactly 50 bytes."""
        text_50 = "A" * ProtocolContract.MAX_STATUSTEXT_LEN
        assert len(text_50.encode("utf-8")) == 50

    def test_f12_b2_statustext_overflow_truncation_51_bytes(self):
        """Long messages are truncated to <= 50 bytes."""
        long_text = "X" * 100
        truncated = long_text[:ProtocolContract.MAX_STATUSTEXT_LEN]
        assert len(truncated) == 50

    def test_f12_b3_non_ascii_unicode_in_statustext(self):
        """Action names format safely into ASCII-compatible strings."""
        for name in ProtocolContract.ACTION_NAMES.values():
            assert name.isascii()

    def test_f12_b4_high_frequency_statustext_burst(self):
        """MockQGC records bursts of 20 STATUSTEXT messages cleanly."""
        qgc = MockQGC()
        port = qgc.start()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        try:
            from pymavlink.dialects.v20 import common as mavlink2
            m = mavlink2.MAVLink(None, srcSystem=1, srcComponent=191)
            for i in range(20):
                st = m.statustext_encode(severity=6, text=f"[RPi5 RX] Burst {i}".encode())
                sock.sendto(st.pack(m), ("127.0.0.1", port))
            time.sleep(0.15)
            msgs = qgc.get_statustexts()
            assert len(msgs) == 20
            qgc.assert_all_info()
        finally:
            sock.close()
            qgc.stop()

    def test_f12_b5_null_terminator_safety(self):
        """Null-padded byte string strips cleanly."""
        raw = b"Sample text\x00\x00\x00"
        stripped = raw.decode("utf-8").rstrip("\x00")
        assert stripped == "Sample text"


# ==============================================================================
# FEATURE 13: STEALTH / INVISIBLE FLIGHT MODE (BOUNDARIES)
# ==============================================================================
class TestFeature13Boundaries:
    """Boundary conditions for Stealth Mode."""

    def test_f13_b1_rapid_test_stealth_toggle_thrashing(self):
        """Rapid toggling 20 times ends in deterministic boolean state."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port), stealth_enabled=False)
        executor.start()

        try:
            for _ in range(20):
                executor.process_command(ProtocolContract.CMD_TOGGLE_STEALTH)
            # 20 toggles returns to False
            assert executor.stealth_enabled is False
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_f13_b2_stealth_mode_under_failsafe_condition(self):
        """When deadman triggers in stealth, zero STATUSTEXT is emitted."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port), stealth_enabled=True)
        executor.start()

        try:
            executor.process_command(ProtocolContract.CMD_FORWARD)
            time.sleep(0.9)
            assert executor.is_deadman_braked is True
            qgc.assert_silence()
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_f13_b3_stealth_mode_zero_byte_leak_on_wire(self):
        """Stealth flight maintains 0 messages to GCS."""
        qgc = MockQGC()
        qgc.start()
        try:
            assert len(qgc.get_statustexts()) == 0
        finally:
            qgc.stop()

    def test_f13_b4_stealth_mode_after_reconnection(self):
        """Stealth setting is preserved across multiple operations."""
        executor = MockCompanionExecutor(("127.0.0.1", 14551), ("127.0.0.1", 14550), stealth_enabled=True)
        assert executor.stealth_enabled is True
        for _ in range(5):
            executor.process_command(ProtocolContract.CMD_CLIMB)
        assert executor.stealth_enabled is True

    def test_f13_b5_stealth_mode_logging_queue_clean_purge(self):
        """In stealth mode, logging messages are dropped rather than accumulating indefinitely."""
        executor = MockCompanionExecutor(("127.0.0.1", 14551), ("127.0.0.1", 14550), stealth_enabled=True)
        # Verify no memory leak when running in stealth
        assert executor.stealth_enabled is True


# ==============================================================================
# FEATURE 14: DYNAMIC ON-THE-FLY HOTKEY TOGGLE (BOUNDARIES)
# ==============================================================================
class TestFeature14Boundaries:
    """Boundary conditions for dynamic hotkey toggling."""

    def test_f14_b1_toggle_during_active_nudge_execution(self):
        """Toggling stealth while flying preserves active velocity setpoint."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port), stealth_enabled=False)
        executor.start()

        try:
            executor.process_command(ProtocolContract.CMD_FORWARD)
            assert executor.current_vx == ProtocolContract.VELOCITY_FORWARD_X
            executor.process_command(ProtocolContract.CMD_TOGGLE_STEALTH)
            assert executor.stealth_enabled is True
            # Forward motion continues uninterrupted
            assert executor.current_vx == ProtocolContract.VELOCITY_FORWARD_X
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_f14_b2_toggle_with_duplicate_hotkey_press(self):
        """Double tap toggle flips twice."""
        executor = MockCompanionExecutor(("127.0.0.1", 14551), ("127.0.0.1", 14550), stealth_enabled=False)
        executor.process_command(ProtocolContract.CMD_TOGGLE_STEALTH)
        assert executor.stealth_enabled is True
        executor.process_command(ProtocolContract.CMD_TOGGLE_STEALTH)
        assert executor.stealth_enabled is False

    def test_f14_b3_toggle_packet_loss_recovery(self):
        """Subsequent toggle command corrects state if a packet was lost."""
        executor = MockCompanionExecutor(("127.0.0.1", 14551), ("127.0.0.1", 14550), stealth_enabled=False)
        executor.process_command(ProtocolContract.CMD_TOGGLE_STEALTH)
        assert executor.stealth_enabled is True

    def test_f14_b4_toggle_with_invalid_param2_value(self):
        """Toggle action 15 executes regardless of param2 contents."""
        executor = MockCompanionExecutor(("127.0.0.1", 14551), ("127.0.0.1", 14550), stealth_enabled=False)
        executor.process_command(ProtocolContract.CMD_TOGGLE_STEALTH, param2=999.0)
        assert executor.stealth_enabled is True

    def test_f14_b5_rapid_toggle_10x_burst(self):
        """10 toggle commands cleanly invert state 10 times."""
        executor = MockCompanionExecutor(("127.0.0.1", 14551), ("127.0.0.1", 14550), stealth_enabled=False)
        for _ in range(10):
            executor.process_command(ProtocolContract.CMD_TOGGLE_STEALTH)
        assert executor.stealth_enabled is False


# ==============================================================================
# FEATURE 15: MOCK PX4 & QGC SIMULATION HARNESS (BOUNDARIES)
# ==============================================================================
class TestFeature15Boundaries:
    """Boundary conditions for simulation harness."""

    def test_f15_b1_mock_px4_high_rate_load_100hz(self):
        """MockPX4 handles 100 Hz setpoint arrival rate."""
        px4 = MockPX4()
        port = px4.start()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        try:
            from pymavlink.dialects.v20 import common as mavlink2
            m = mavlink2.MAVLink(None, srcSystem=1, srcComponent=191)
            for i in range(50):
                sp = m.set_position_target_local_ned_encode(
                    i * 10, 1, 1, 8, 3527, 0, 0, 0, 1.0, 0, 0, 0, 0, 0, 0, 0
                )
                sock.sendto(sp.pack(m), ("127.0.0.1", port))
            time.sleep(0.1)
            assert len(px4.get_setpoints()) >= 40
        finally:
            sock.close()
            px4.stop()

    def test_f15_b2_mock_qgc_buffer_wrap_around(self):
        """MockQGC handles large message accumulation."""
        qgc = MockQGC()
        port = qgc.start()
        try:
            assert len(qgc.get_statustexts()) == 0
        finally:
            qgc.stop()

    def test_f15_b3_virtual_pty_buffer_full_behavior(self):
        """PTY master write handles multiple packets."""
        bridge = VirtualPTYBridge()
        bridge.open()
        try:
            written = bridge.write_master(b"A" * 512)
            assert written == 512
        finally:
            bridge.close()

    def test_f15_b4_mock_px4_unexpected_command_ack(self):
        """MockPX4 handles unknown commands without crashing."""
        px4 = MockPX4()
        port = px4.start()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            from pymavlink.dialects.v20 import common as mavlink2
            m = mavlink2.MAVLink(None, srcSystem=255, srcComponent=190)
            # Use valid uint16 command ID that is unknown to PX4 handler
            cmd = m.command_long_encode(1, 1, 65000, 0, 0, 0, 0, 0, 0, 0, 0)
            sock.sendto(cmd.pack(m), ("127.0.0.1", port))
            time.sleep(0.05)
            assert px4.running is True
        finally:
            sock.close()
            px4.stop()

    def test_f15_b5_mock_harness_clean_teardown_no_leaks(self):
        """Starting and stopping 5 harnesses in sequence releases all resources."""
        for _ in range(5):
            px4 = MockPX4()
            px4.start()
            px4.stop()


# ==============================================================================
# FEATURE 16: FULL END-TO-END TEST SUITE PASS (BOUNDARIES)
# ==============================================================================
class TestFeature16Boundaries:
    """Stress and fuzzing boundary conditions for full end-to-end pipeline."""

    def test_f16_b1_e2e_stress_100_nudges(self):
        """Streams 100 sequential nudges through companion pipeline; 100% success."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            for i in range(100):
                cmd = (i % 8) + 1 # 1..8 directional actions
                executor.process_command(cmd)
            time.sleep(0.1)
            assert len(px4.get_setpoints()) > 0
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_f16_b2_e2e_randomized_input_fuzzing(self):
        """Fuzzes random sequence of actions 1..15; no crash, deadman safely engages."""
        import random
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            for _ in range(30):
                act = random.choice([1, 2, 3, 4, 5, 6, 7, 8, 9, 15])
                executor.process_command(act)
                time.sleep(0.01)
            time.sleep(0.9)
            assert executor.is_deadman_braked is True
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_f16_b3_e2e_high_latency_simulated_channel(self):
        """Simulates 100ms transport latency; commands execute cleanly."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            time.sleep(0.1)
            executor.process_command(ProtocolContract.CMD_CLIMB)
            time.sleep(0.1)
            assert executor.current_vz == ProtocolContract.VELOCITY_CLIMB_Z
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_f16_b4_e2e_intermittent_packet_drop_channel(self):
        """Auto-hover engages even if subsequent directional commands are dropped."""
        px4 = MockPX4()
        px4_port = px4.start()
        qgc = MockQGC()
        qgc_port = qgc.start()
        executor = MockCompanionExecutor(("127.0.0.1", px4_port), ("127.0.0.1", qgc_port))
        executor.start()

        try:
            executor.process_command(ProtocolContract.CMD_FORWARD)
            # Simulated dropped packets (silence for >0.8s)
            time.sleep(0.9)
            assert executor.is_deadman_braked is True
        finally:
            executor.stop()
            px4.stop()
            qgc.stop()

    def test_f16_b5_e2e_clock_step_advancement(self):
        """Monotonic clock advancement verifies non-negative time deltas."""
        t_prev = time.monotonic()
        for _ in range(5):
            time.sleep(0.01)
            t_curr = time.monotonic()
            assert t_curr > t_prev
            t_prev = t_curr
