"""
manual_rpi/tests/test_executor.py — Unit & Integration Tests for Flight Executor & Receiver
===========================================================================================
Validates:
1. Metric nudge translation (Forward, Backward, Left, Right, Climb, Descend, Yaw, Stop).
2. Dynamic typemask control (3527 velocity, 1479 yaw rate, 4088 position hold).
3. 20 Hz offboard setpoint streaming in MAV_FRAME_BODY_NED (8) to satisfy PX4 keepalive (<0.5s).
4. 0.8s (<1.0s) Deadman auto-hover braking watchdog and immediate emergency stop override.
5. Dynamic Logging & Stealth Control (Test Mode severity=6 INFO vs complete Stealth suppression).
6. TeleopReceiver daemon: serial resolution, 1 Hz companion heartbeat (compid=191),
   COMMAND_LONG #31010 decoding, sequence deduplication, and flight dispatching.
"""

from __future__ import annotations

import os
import socket
import time

# Enforce MAVLink 2.0
os.environ["MAVLINK20"] = "1"

from pymavlink.dialects.v20 import common as mavlink2

from manual_rpi.config import (
    COMPANION_COMPID,
    COMPANION_SYSID,
    CUBE_COMPID,
    DEADMAN_TIMEOUT_S,
    MASK_POSITION_HOLD,
    MASK_VELOCITY_HOLD,
    MASK_VELOCITY_WITH_YAW_RATE,
    MAV_CMD_USER_1,
    MAV_FRAME_BODY_NED,
    MAV_SEVERITY_INFO,
    MAV_TYPE_ONBOARD_CONTROLLER,
    OFFBOARD_STREAM_RATE_HZ,
    TARGET_SYSTEM_ID,
    VELOCITY_BACKWARD_X,
    VELOCITY_CLIMB_Z,
    VELOCITY_DESCEND_Z,
    VELOCITY_FORWARD_X,
    VELOCITY_LEFT_Y,
    VELOCITY_RIGHT_Y,
    VELOCITY_YAW_RATE_RAD_S,
    ActionCode,
    is_severity_allowed,
    resolve_serial_port,
)
from manual_rpi.flight_executor import FlightExecutor
from manual_rpi.receiver import TeleopReceiver
from manual_rpi.tests.mock_harness import (
    MockPX4,
    MockQGC,
)


# ==============================================================================
# 1. NUDGE TRANSLATION & FLIGHT DYNAMICS UNIT TESTS
# ==============================================================================
class TestNudgeTranslationAndDynamics:
    """Verifies that ActionCodes 1..15 translate into exact metric FRD velocities & typemasks."""

    def test_forward_nudge_translates_correctly(self):
        """CMD_FORWARD sets vx=1.0, others=0.0, typemask=3527."""
        executor = FlightExecutor()
        executor.process_command(ActionCode.CMD_FORWARD)

        assert executor.current_vx == VELOCITY_FORWARD_X  # 1.0 m/s
        assert executor.current_vy == 0.0
        assert executor.current_vz == 0.0
        assert executor.current_yaw_rate == 0.0
        assert executor.current_type_mask == MASK_VELOCITY_HOLD  # 3527
        assert executor.is_deadman_braked is False
        assert executor.last_nudge_time > 0.0

    def test_backward_nudge_translates_correctly(self):
        """CMD_BACKWARD sets vx=-1.0, others=0.0, typemask=3527."""
        executor = FlightExecutor()
        executor.process_command(ActionCode.CMD_BACKWARD)

        assert executor.current_vx == VELOCITY_BACKWARD_X  # -1.0 m/s
        assert executor.current_vy == 0.0
        assert executor.current_vz == 0.0
        assert executor.current_yaw_rate == 0.0
        assert executor.current_type_mask == MASK_VELOCITY_HOLD  # 3527
        assert executor.is_deadman_braked is False

    def test_left_nudge_translates_correctly(self):
        """CMD_LEFT sets vy=-0.5, others=0.0, typemask=3527."""
        executor = FlightExecutor()
        executor.process_command(ActionCode.CMD_LEFT)

        assert executor.current_vx == 0.0
        assert executor.current_vy == VELOCITY_LEFT_Y  # -0.5 m/s
        assert executor.current_vz == 0.0
        assert executor.current_yaw_rate == 0.0
        assert executor.current_type_mask == MASK_VELOCITY_HOLD  # 3527
        assert executor.is_deadman_braked is False

    def test_right_nudge_translates_correctly(self):
        """CMD_RIGHT sets vy=+0.5, others=0.0, typemask=3527."""
        executor = FlightExecutor()
        executor.process_command(ActionCode.CMD_RIGHT)

        assert executor.current_vx == 0.0
        assert executor.current_vy == VELOCITY_RIGHT_Y  # +0.5 m/s
        assert executor.current_vz == 0.0
        assert executor.current_yaw_rate == 0.0
        assert executor.current_type_mask == MASK_VELOCITY_HOLD  # 3527
        assert executor.is_deadman_braked is False

    def test_climb_nudge_translates_correctly(self):
        """CMD_CLIMB sets vz=-0.5 (negative in NED is up), others=0.0, typemask=3527."""
        executor = FlightExecutor()
        executor.process_command(ActionCode.CMD_CLIMB)

        assert executor.current_vx == 0.0
        assert executor.current_vy == 0.0
        assert executor.current_vz == VELOCITY_CLIMB_Z  # -0.5 m/s
        assert executor.current_yaw_rate == 0.0
        assert executor.current_type_mask == MASK_VELOCITY_HOLD  # 3527
        assert executor.is_deadman_braked is False

    def test_descend_nudge_translates_correctly(self):
        """CMD_DESCEND sets vz=+0.5 (positive in NED is down), others=0.0, typemask=3527."""
        executor = FlightExecutor()
        executor.process_command(ActionCode.CMD_DESCEND)

        assert executor.current_vx == 0.0
        assert executor.current_vy == 0.0
        assert executor.current_vz == VELOCITY_DESCEND_Z  # +0.5 m/s
        assert executor.current_yaw_rate == 0.0
        assert executor.current_type_mask == MASK_VELOCITY_HOLD  # 3527
        assert executor.is_deadman_braked is False

    def test_yaw_left_nudge_translates_correctly(self):
        """CMD_YAW_LEFT sets yaw_rate=-0.349066 rad/s (-20 deg/s), typemask=1479."""
        executor = FlightExecutor()
        executor.process_command(ActionCode.CMD_YAW_LEFT)

        assert executor.current_vx == 0.0
        assert executor.current_vy == 0.0
        assert executor.current_vz == 0.0
        assert executor.current_yaw_rate == -VELOCITY_YAW_RATE_RAD_S
        assert executor.current_type_mask == MASK_VELOCITY_WITH_YAW_RATE  # 1479
        assert executor.is_deadman_braked is False

    def test_yaw_right_nudge_translates_correctly(self):
        """CMD_YAW_RIGHT sets yaw_rate=+0.349066 rad/s (+20 deg/s), typemask=1479."""
        executor = FlightExecutor()
        executor.process_command(ActionCode.CMD_YAW_RIGHT)

        assert executor.current_vx == 0.0
        assert executor.current_vy == 0.0
        assert executor.current_vz == 0.0
        assert executor.current_yaw_rate == VELOCITY_YAW_RATE_RAD_S
        assert executor.current_type_mask == MASK_VELOCITY_WITH_YAW_RATE  # 1479
        assert executor.is_deadman_braked is False

    def test_emergency_stop_zeros_velocity_and_engages_position_hold(self):
        """CMD_STOP_HOVER immediately zeros all velocity components and engages position hold."""
        executor = FlightExecutor()
        # First set in motion
        executor.process_command(ActionCode.CMD_FORWARD)
        assert executor.current_vx == 1.0
        assert executor.is_deadman_braked is False

        # Now emergency stop
        executor.process_command(ActionCode.CMD_STOP_HOVER)
        assert executor.current_vx == 0.0
        assert executor.current_vy == 0.0
        assert executor.current_vz == 0.0
        assert executor.current_yaw_rate == 0.0
        assert executor.current_type_mask == MASK_POSITION_HOLD  # 4088
        assert executor.is_deadman_braked is True

    def test_phase_skip_command_creates_flag_file(self):
        """CMD_SKIP_PHASE writes to IPC flag file /tmp/aerothon_skip_phase.flag."""
        flag_path = "/tmp/aerothon_skip_phase.flag"
        if os.path.exists(flag_path):
            os.remove(flag_path)

        executor = FlightExecutor()
        executor.process_command(ActionCode.CMD_SKIP_PHASE)
        assert os.path.exists(flag_path)
        if os.path.exists(flag_path):
            os.remove(flag_path)


# ==============================================================================
# 2. OFFBOARD 20 HZ SETPOINT STREAMING TESTS
# ==============================================================================
class TestOffboardSetpointStreaming:
    """Verifies continuous 20 Hz streaming, MAV_FRAME_BODY_NED, and keepalive delivery."""

    def test_offboard_stream_frequency_is_20hz(self):
        """Streaming cadence is 20 Hz (interval 0.05s)."""
        executor = FlightExecutor()
        assert executor.stream_rate_hz == OFFBOARD_STREAM_RATE_HZ
        assert executor.stream_interval_s == 0.05

    def test_offboard_streaming_to_mock_px4(self):
        """Streams SET_POSITION_TARGET_LOCAL_NED setpoints to MockPX4 at >= 20 Hz."""
        px4 = MockPX4()
        px4_port = px4.start()

        executor = FlightExecutor(px4_target=("127.0.0.1", px4_port))
        executor.start()

        try:
            # Wait for at least 5 setpoints
            sps = px4.wait_for_setpoints(min_count=5, timeout=1.0)
            assert len(sps) >= 5

            # Verify coordinate frame is MAV_FRAME_BODY_NED (8)
            for sp in sps:
                assert sp.coordinate_frame == MAV_FRAME_BODY_NED  # 8
                assert sp.target_system == TARGET_SYSTEM_ID  # 1
                assert sp.target_component == CUBE_COMPID  # 1

            # Check interval between consecutive setpoints is ~0.05s (20 Hz)
            intervals = [sps[i+1].timestamp - sps[i].timestamp for i in range(len(sps)-1)]
            avg_interval = sum(intervals) / len(intervals)
            assert 0.03 <= avg_interval <= 0.08, f"Average interval {avg_interval} not close to 0.05s"
        finally:
            executor.stop()
            px4.stop()

    def test_offboard_dynamic_velocity_streaming(self):
        """When nudged forward, stream delivers forward velocity setpoints to MockPX4."""
        px4 = MockPX4()
        px4_port = px4.start()

        executor = FlightExecutor(px4_target=("127.0.0.1", px4_port))
        executor.start()

        try:
            # Send forward command
            executor.process_command(ActionCode.CMD_FORWARD)
            time.sleep(0.12)

            sps = px4.wait_for_setpoints(min_count=3, timeout=0.5)
            # Find setpoints reflecting forward command
            fwd_sps = [sp for sp in sps if sp.vx == VELOCITY_FORWARD_X]
            assert len(fwd_sps) >= 1
            assert fwd_sps[0].type_mask == MASK_VELOCITY_HOLD  # 3527
        finally:
            executor.stop()
            px4.stop()


# ==============================================================================
# 3. DEADMAN AUTO-HOVER BRAKING WATCHDOG TESTS
# ==============================================================================
class TestDeadmanAutoHoverWatchdog:
    """Verifies that cessation of commands triggers auto-hover within 0.8s (<1.0s)."""

    def test_deadman_timeout_configured_to_0_8s(self):
        """Deadman timeout is set to 0.8s (<1.0s acceptance criterion)."""
        executor = FlightExecutor()
        assert executor.deadman_timeout_s == DEADMAN_TIMEOUT_S
        assert executor.deadman_timeout_s == 0.8
        assert executor.deadman_timeout_s < 1.0

    def test_deadman_timer_resets_on_consecutive_nudges(self):
        """Consecutive nudges continuously update last_nudge_time, preventing brake."""
        executor = FlightExecutor()
        executor.start()

        try:
            executor.process_command(ActionCode.CMD_FORWARD)
            t1 = executor.last_nudge_time
            time.sleep(0.2)
            executor.process_command(ActionCode.CMD_FORWARD)
            t2 = executor.last_nudge_time

            assert t2 > t1
            assert executor.is_deadman_braked is False
            assert executor.current_vx == 1.0
        finally:
            executor.stop()

    def test_deadman_auto_hover_engages_after_0_8s(self):
        """After 0.8s of silence, deadman watchdog engages auto-hover and zeros velocities."""
        executor = FlightExecutor()
        executor.start()

        try:
            # Command right movement
            executor.process_command(ActionCode.CMD_RIGHT)
            assert executor.current_vy == VELOCITY_RIGHT_Y
            assert executor.is_deadman_braked is False

            # Wait 0.88s (> 0.8s deadman timeout, strictly < 1.0s)
            time.sleep(0.88)

            assert executor.is_deadman_braked is True
            assert executor.current_vx == 0.0
            assert executor.current_vy == 0.0
            assert executor.current_vz == 0.0
            assert executor.current_yaw_rate == 0.0
            assert executor.current_type_mask == MASK_POSITION_HOLD  # 4088
        finally:
            executor.stop()

    def test_emergency_stop_overrides_deadman_with_zero_delay(self):
        """CMD_STOP_HOVER halts motion immediately without waiting for the 0.8s timeout."""
        executor = FlightExecutor()
        executor.start()

        try:
            executor.process_command(ActionCode.CMD_FORWARD)
            assert executor.is_deadman_braked is False

            t_before = time.monotonic()
            executor.process_command(ActionCode.CMD_STOP_HOVER)
            t_after = time.monotonic()

            assert (t_after - t_before) < 0.05  # Instantaneous
            assert executor.is_deadman_braked is True
            assert executor.current_vx == 0.0
            assert executor.current_type_mask == MASK_POSITION_HOLD
        finally:
            executor.stop()


# ==============================================================================
# 4. DYNAMIC LOGGING & STEALTH CONTROL TESTS
# ==============================================================================
class TestDynamicLoggingAndStealthControl:
    """Verifies Test Mode INFO STATUSTEXT emission vs complete Stealth Mode suppression."""

    def test_test_mode_emits_info_statustext_on_rx_and_exec(self):
        """In Test Mode, command receipt and execution emit STATUSTEXT with severity=6."""
        qgc = MockQGC()
        qgc_port = qgc.start()

        executor = FlightExecutor(qgc_target=("127.0.0.1", qgc_port), stealth_enabled=False)
        executor.start()

        try:
            executor.process_command(ActionCode.CMD_CLIMB)
            time.sleep(0.1)

            texts = qgc.get_statustexts()
            # Must have received at least RX and Executed messages
            assert len(texts) >= 2

            # All severities must be MAV_SEVERITY_INFO (6)
            for st in texts:
                assert st.severity == MAV_SEVERITY_INFO
                assert is_severity_allowed(st.severity) is True
                assert len(st.text) <= 50

            rx_msgs = [t for t in texts if "[RPi5 RX]" in t.text]
            exec_msgs = [t for t in texts if "[RPi5->Cube] Executed:" in t.text]
            assert len(rx_msgs) >= 1
            assert len(exec_msgs) >= 1
        finally:
            executor.stop()
            qgc.stop()

    def test_stealth_mode_completely_suppresses_statustext(self):
        """In Stealth Mode, zero STATUSTEXT messages are transmitted."""
        qgc = MockQGC()
        qgc_port = qgc.start()

        executor = FlightExecutor(qgc_target=("127.0.0.1", qgc_port), stealth_enabled=True)
        executor.start()

        try:
            executor.process_command(ActionCode.CMD_FORWARD)
            executor.process_command(ActionCode.CMD_RIGHT)
            executor.process_command(ActionCode.CMD_STOP_HOVER)
            time.sleep(0.1)

            texts = qgc.get_statustexts()
            assert len(texts) == 0, "Stealth Mode leaked STATUSTEXT messages!"

            # But flight actions still executed normally!
            assert executor.executed_commands_count == 3
            assert executor.is_deadman_braked is True
        finally:
            executor.stop()
            qgc.stop()

    def test_dynamic_stealth_toggle_flips_mode(self):
        """CMD_TOGGLE_STEALTH dynamically flips between Test and Stealth modes."""
        qgc = MockQGC()
        qgc_port = qgc.start()

        executor = FlightExecutor(qgc_target=("127.0.0.1", qgc_port), stealth_enabled=False)
        executor.start()

        try:
            assert executor.stealth_enabled is False

            # Toggle to stealth
            executor.process_command(ActionCode.CMD_TOGGLE_STEALTH)
            assert executor.stealth_enabled is True

            # Nudge in stealth: no log to QGC
            qgc.clear_statustexts()
            executor.process_command(ActionCode.CMD_BACKWARD)
            time.sleep(0.08)
            assert len(qgc.get_statustexts()) == 0

            # Toggle back to test mode
            executor.process_command(ActionCode.CMD_TOGGLE_STEALTH)
            assert executor.stealth_enabled is False
            time.sleep(0.08)

            # Check for TEST MODE announcement
            texts = qgc.get_statustexts()
            assert any("TEST MODE" in t.text for t in texts)
        finally:
            executor.stop()
            qgc.stop()


# ==============================================================================
# 5. TELEOP RECEIVER DAEMON & ROUTING TESTS
# ==============================================================================
class TestTeleopReceiverDaemon:
    """Verifies companion receiver: port resolution, compid 191 heartbeat, and command dispatch."""

    def test_serial_port_auto_detection_resolution(self):
        """resolve_serial_port handles dry-run and network targets cleanly."""
        res_udp = resolve_serial_port("udpin:127.0.0.1:14551", dry_run=False)
        assert res_udp == "udpin:127.0.0.1:14551"

        res_dry = resolve_serial_port("/dev/ttyACM0", dry_run=True)
        assert res_dry == "/dev/ttyACM0"

    def test_receiver_decodes_command_long_and_dispatches_to_executor(self):
        """TeleopReceiver receives COMMAND_LONG over UDP, deduplicates, and dispatches."""
        # Setup UDP ports
        recv_port = 14610
        send_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        receiver = TeleopReceiver(
            udp_target=f"udpin:127.0.0.1:{recv_port}",
            dry_run=False,
            stealth_enabled=False,
        )
        receiver.start()

        try:
            time.sleep(0.1)

            # Ground sender MAVLink encoder
            sender_mav = mavlink2.MAVLink(None, srcSystem=255, srcComponent=190)

            # Send COMMAND_LONG #31010 for CMD_FORWARD (param1=1.0) with seq=1
            cmd_msg = sender_mav.command_long_encode(
                target_system=TARGET_SYSTEM_ID,
                target_component=COMPANION_COMPID,  # 191
                command=MAV_CMD_USER_1,  # 31010
                confirmation=0,
                param1=float(ActionCode.CMD_FORWARD),
                param2=0.0,
                param3=0.0,
                param4=0.0,
                param5=0.0,
                param6=0.0,
                param7=1.0,  # seq 1
            )
            send_sock.sendto(cmd_msg.pack(sender_mav), ("127.0.0.1", recv_port))

            # Wait for processing
            time.sleep(0.15)

            # Verify executor received and executed command
            assert receiver.executor.current_vx == VELOCITY_FORWARD_X  # 1.0 m/s
            assert receiver.executor.is_deadman_braked is False

            # Send duplicate packet with same sequence number (seq=1)
            receiver.executor.current_vx = 0.0  # reset to verify if processed
            send_sock.sendto(cmd_msg.pack(sender_mav), ("127.0.0.1", recv_port))
            time.sleep(0.1)

            # Verify duplicate was rejected (did not overwrite vx)
            assert receiver.executor.current_vx == 0.0

            # Send new packet with seq=2 for CMD_STOP_HOVER
            stop_msg = sender_mav.command_long_encode(
                target_system=TARGET_SYSTEM_ID,
                target_component=COMPANION_COMPID,
                command=MAV_CMD_USER_1,
                confirmation=0,
                param1=float(ActionCode.CMD_STOP_HOVER),
                param2=0.0,
                param3=0.0,
                param4=0.0,
                param5=0.0,
                param6=0.0,
                param7=2.0,  # seq 2
            )
            send_sock.sendto(stop_msg.pack(sender_mav), ("127.0.0.1", recv_port))
            time.sleep(0.15)

            # Verify stop command was processed
            assert receiver.executor.is_deadman_braked is True
        finally:
            receiver.stop()
            send_sock.close()

    def test_receiver_companion_heartbeat_has_compid_191(self):
        """TeleopReceiver emits companion heartbeat with sysid=1, compid=191."""
        recv_port = 14620
        listen_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        listen_sock.bind(("127.0.0.1", recv_port))
        listen_sock.settimeout(1.5)

        receiver = TeleopReceiver(
            udp_target=f"udpout:127.0.0.1:{recv_port}",
            dry_run=False,
        )
        receiver.start()

        try:
            # Capture heartbeat (may receive 20 Hz setpoints first)
            deadline = time.monotonic() + 1.5
            found_hb = None
            while time.monotonic() < deadline:
                try:
                    data, _ = listen_sock.recvfrom(1024)
                except socket.timeout:
                    break
                mav_parser = mavlink2.MAVLink(None)
                msgs = mav_parser.parse_buffer(data)
                if msgs:
                    for m in msgs:
                        if m.get_type() == 'HEARTBEAT':
                            found_hb = m
                            break
                if found_hb:
                    break

            assert found_hb is not None, 'Heartbeat not received within timeout'
            assert found_hb.get_srcSystem() == COMPANION_SYSID  # 1
            assert found_hb.get_srcComponent() == COMPANION_COMPID  # 191
            assert found_hb.type == MAV_TYPE_ONBOARD_CONTROLLER  # 18
        finally:
            receiver.stop()
            listen_sock.close()
