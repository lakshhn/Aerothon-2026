"""
manual_rpi/tests/test_sender.py — Unit and Contract Tests for Teleop Sender
===========================================================================
Validates Milestone 2 (Laptop Background Hotkey Teleop Sender):
- TeleopSender / KeyCommandSender initialization and configuration
- 3-tier key resolution (NumPad, F-keys, modifiers, layout modes)
- 5 Hz rate limiting, 50ms inter-key guard, 0ms emergency stop override
- 16-bit rolling sequence numbering
- MAVLink 2.0 COMMAND_LONG (#31010), NAMED_VALUE_INT (#253), 1 Hz GCS Heartbeat
- Dynamic stealth mode toggle
- Thread-safe socket concurrency and auto-recovery on network drops
- Headless CLI and argument parser
"""

from __future__ import annotations

import os
import socket
import threading
from typing import Optional

from manual_rpi.config import (
    CMD_BACKWARD,
    CMD_CLIMB,
    CMD_DESCEND,
    CMD_FORWARD,
    CMD_LAND,
    CMD_LEFT,
    CMD_PAYLOAD_DROP,
    CMD_QR_LOCK,
    CMD_RIGHT,
    CMD_SKIP_PHASE,
    CMD_STOP_HOVER,
    CMD_TOGGLE_STEALTH,
    CMD_YAW_LEFT,
    CMD_YAW_RIGHT,
    GCS_COMPID,
    GCS_SYSID,
    MAV_CMD_USER_1,
    MAV_TYPE_GCS,
    RateLimiter,
    STEALTH_FLAG_OFF,
    STEALTH_FLAG_ON,
    SequenceCounter,
    TARGET_COMPONENT_ID,
    TARGET_SYSTEM_ID,
    TELEMETRY_RADIO_BAUD,
)
from manual_rpi.teleop_sender import (
    KeyCommandSender,
    TeleopSender,
    build_arg_parser,
)

from pymavlink import mavutil

import pytest

# Enforce MAVLink 2.0 globally
os.environ["MAVLINK20"] = "1"


class MockKey:
    """Mock key event structure for testing on_press / on_release."""
    def __init__(
        self,
        name: Optional[str] = None,
        vk: Optional[int] = None,
        char: Optional[str] = None,
    ) -> None:
        self.name = name
        self.vk = vk
        self.char = char


def find_free_udp_port() -> int:
    """Find and return an available ephemeral UDP port."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


# ==============================================================================
# 1. INITIALIZATION & CONFIGURATION TESTS
# ==============================================================================

class TestTeleopSenderInitialization:
    """Validates constructor defaults, parameters, and aliases."""

    def test_alias_equivalence(self):
        """TeleopSender and KeyCommandSender are identical aliases."""
        assert TeleopSender is KeyCommandSender

    def test_default_initialization_parameters(self):
        """Default arguments match system specification."""
        sender = TeleopSender()
        assert sender.sysid == GCS_SYSID  # 255
        assert sender.compid == GCS_COMPID  # 190
        assert sender.target_sysid == TARGET_SYSTEM_ID  # 1
        assert sender.target_compid == TARGET_COMPONENT_ID  # 191
        assert sender.baudrate == TELEMETRY_RADIO_BAUD  # 57600
        assert sender.layout_mode == "aviation"
        assert sender.stealth_mode is False
        assert sender.is_connected is False
        assert sender.cmd_count == 0
        assert sender.last_cmd_id is None
        assert sender.shift_pressed is False

    def test_custom_parameters_initialization(self):
        """Custom parameters are preserved correctly."""
        custom_limiter = RateLimiter(debounce_interval_s=0.10)
        custom_seq = SequenceCounter(start=100)
        sender = TeleopSender(
            target_url="udpout:127.0.0.1:14999",
            baudrate=115200,
            sysid=200,
            compid=150,
            target_sysid=2,
            target_compid=192,
            layout_mode="vertical",
            rate_limiter=custom_limiter,
            seq_counter=custom_seq,
        )
        assert sender.target_url == "udpout:127.0.0.1:14999"
        assert sender.baudrate == 115200
        assert sender.sysid == 200
        assert sender.compid == 150
        assert sender.target_sysid == 2
        assert sender.target_compid == 192
        assert sender.layout_mode == "vertical"
        assert sender.rate_limiter is custom_limiter
        assert sender.seq_counter is custom_seq
        assert sender.seq == 100


# ==============================================================================
# 2. KEY RESOLUTION & MODIFIER TESTS
# ==============================================================================

class TestTeleopSenderKeyResolution:
    """Validates 3-tier key resolution via on_press / on_release callbacks."""

    @pytest.fixture
    def sender(self):
        port = find_free_udp_port()
        s = TeleopSender(target_url=f"udpout:127.0.0.1:{port}", auto_connect=False)
        yield s
        s.close()

    def test_numpad_digits_resolution(self, sender):
        """NumPad keys resolve to corresponding canonical flight commands."""
        test_cases = [
            (MockKey(char="9"), CMD_CLIMB),
            (MockKey(char="7"), CMD_DESCEND),
            (MockKey(char="8"), CMD_FORWARD),
            (MockKey(char="2"), CMD_BACKWARD),
            (MockKey(char="4"), CMD_LEFT),
            (MockKey(char="6"), CMD_RIGHT),
            (MockKey(char="1"), CMD_YAW_LEFT),
            (MockKey(char="3"), CMD_YAW_RIGHT),  # aviation default
            (MockKey(char="5"), CMD_STOP_HOVER),
        ]
        for key, expected_cmd in test_cases:
            sender.rate_limiter.reset()
            sender.on_press(key)
            assert sender.last_cmd_id == expected_cmd

    def test_numpad_vertical_layout_mode(self):
        """Under vertical layout, Num 3 resolves to CMD_DESCEND."""
        port = find_free_udp_port()
        sender = TeleopSender(target_url=f"udpout:127.0.0.1:{port}", layout_mode="vertical")
        sender.on_press(MockKey(char="3"))
        assert sender.last_cmd_id == CMD_DESCEND
        sender.close()

    def test_function_keys_resolution(self, sender):
        """Laptop function keys resolve correctly."""
        f_cases = [
            ("f1", CMD_YAW_LEFT),
            ("f2", CMD_YAW_RIGHT),
            ("f3", CMD_CLIMB),
            ("f4", CMD_DESCEND),
            ("page_up", CMD_CLIMB),
            ("page_down", CMD_DESCEND),
            ("f9", CMD_FORWARD),
            ("f10", CMD_BACKWARD),
            ("f11", CMD_LEFT),
            ("f12", CMD_PAYLOAD_DROP),
            ("f7", CMD_QR_LOCK),
            ("f8", CMD_SKIP_PHASE),
            ("f6", CMD_LAND),
            ("space", CMD_STOP_HOVER),
            ("pause", CMD_STOP_HOVER),
        ]
        for name, expected_cmd in f_cases:
            sender.rate_limiter.reset()
            sender.on_press(MockKey(name=name))
            assert sender.last_cmd_id == expected_cmd

    def test_shift_f11_dynamic_right_nudge(self, sender):
        """F11 alone commands LEFT; Shift+F11 commands RIGHT."""
        sender.rate_limiter.reset()
        sender.on_press(MockKey(name="f11"))
        assert sender.last_cmd_id == CMD_LEFT

        # Hold shift
        sender.rate_limiter.reset()
        sender.on_press(MockKey(name="shift"))
        assert sender.shift_pressed is True

        sender.on_press(MockKey(name="f11"))
        assert sender.last_cmd_id == CMD_RIGHT

        # Release shift
        sender.rate_limiter.reset()
        sender.on_release(MockKey(name="shift"))
        assert sender.shift_pressed is False

        sender.on_press(MockKey(name="f11"))
        assert sender.last_cmd_id == CMD_LEFT

    def test_unmapped_keys_ignored_cleanly(self, sender):
        """Unmapped keys do not raise exceptions or change last_cmd_id."""
        sender.on_press(MockKey(name="f11"))
        assert sender.last_cmd_id == CMD_LEFT

        sender.on_press(MockKey(char="z"))
        assert sender.last_cmd_id == CMD_LEFT

        sender.on_press(None)
        assert sender.last_cmd_id == CMD_LEFT


# ==============================================================================
# 3. RATE LIMITING & DEBOUNCE TESTS
# ==============================================================================

class TestTeleopSenderRateLimiting:
    """Validates 5 Hz repeat cap, 50ms inter-key guard, and 0ms stop override."""

    @pytest.fixture
    def sender(self):
        port = find_free_udp_port()
        s = TeleopSender(target_url=f"udpout:127.0.0.1:{port}", auto_connect=False)
        yield s
        s.close()

    def test_held_key_5hz_rate_limit(self, sender):
        """Repeated identical commands within 200ms are throttled."""
        t0 = 1000.0
        assert sender.send_command(CMD_FORWARD, now=t0) is True
        # Throttled before 200ms
        assert sender.send_command(CMD_FORWARD, now=t0 + 0.05) is False
        assert sender.send_command(CMD_FORWARD, now=t0 + 0.15) is False
        # Permitted at >= 200ms
        assert sender.send_command(CMD_FORWARD, now=t0 + 0.20) is True

    def test_alternating_key_50ms_guard_gap(self, sender):
        """Switching between distinct keys requires 50ms guard time."""
        t0 = 1000.0
        assert sender.send_command(CMD_LEFT, now=t0) is True
        # Different key sent within 20ms must be throttled
        assert sender.send_command(CMD_RIGHT, now=t0 + 0.02) is False
        # Permitted after 50ms guard gap
        assert sender.send_command(CMD_RIGHT, now=t0 + 0.051) is True

    def test_emergency_stop_zero_delay_override(self, sender):
        """CMD_STOP_HOVER immediately bypasses debounce and guard intervals."""
        t0 = 1000.0
        assert sender.send_command(CMD_FORWARD, now=t0) is True
        # Emergency stop sent just 1ms later must transmit immediately
        assert sender.send_command(CMD_STOP_HOVER, now=t0 + 0.001) is True

    def test_force_flag_bypasses_rate_limiter(self, sender):
        """force=True bypasses the rate limiter for testing/diagnostic pulses."""
        t0 = 1000.0
        assert sender.send_command(CMD_FORWARD, now=t0) is True
        assert sender.send_command(CMD_FORWARD, now=t0 + 0.01, force=True) is True


# ==============================================================================
# 4. SEQUENCE NUMBERING & ROLLOVER TESTS
# ==============================================================================

class TestTeleopSenderSequenceNumbering:
    """Validates 16-bit rolling sequence increment and rollover."""

    def test_sequence_increments_per_command(self):
        """Each valid command increments the sequence counter."""
        port = find_free_udp_port()
        sender = TeleopSender(target_url=f"udpout:127.0.0.1:{port}", auto_connect=False)
        t = 1000.0

        assert sender.seq == 0
        sender.send_command(CMD_CLIMB, now=t)
        assert sender.seq == 1
        sender.send_command(CMD_CLIMB, now=t + 0.25)
        assert sender.seq == 2
        sender.close()

    def test_16bit_rollover(self):
        """Sequence counter wraps around from 65535 to 0."""
        port = find_free_udp_port()
        counter = SequenceCounter(start=65534)
        sender = TeleopSender(
            target_url=f"udpout:127.0.0.1:{port}",
            seq_counter=counter,
            auto_connect=False,
        )
        t = 1000.0

        sender.send_command(CMD_FORWARD, now=t)
        assert sender.seq == 65535
        sender.send_command(CMD_FORWARD, now=t + 0.25)
        assert sender.seq == 0
        sender.send_command(CMD_FORWARD, now=t + 0.50)
        assert sender.seq == 1
        sender.close()


# ==============================================================================
# 5. MAVLINK PACKET PROTOCOL & LOOPBACK TRANSMISSION TESTS
# ==============================================================================

class TestTeleopSenderMAVLinkProtocol:
    """Validates end-to-end MAVLink packet transmission over local UDP loopback."""

    @pytest.fixture
    def udp_pair(self):
        port = find_free_udp_port()
        rx_target = f"udpin:127.0.0.1:{port}"
        tx_target = f"udpout:127.0.0.1:{port}"

        rx_mav = mavutil.mavlink_connection(rx_target)
        sender = TeleopSender(
            target_url=tx_target,
            auto_connect=True,
        )
        yield rx_mav, sender
        sender.close()
        rx_mav.close()

    def test_gcs_heartbeat_packet_format(self, udp_pair):
        """1.0 Hz GCS Heartbeat is received with correct IDs and type."""
        rx_mav, sender = udp_pair
        msg = rx_mav.recv_match(type="HEARTBEAT", blocking=True, timeout=2.0)
        assert msg is not None
        assert msg.get_srcSystem() == GCS_SYSID  # 255
        assert msg.get_srcComponent() == GCS_COMPID  # 190
        assert msg.type == MAV_TYPE_GCS  # 6

    def test_command_long_packet_framing(self, udp_pair):
        """COMMAND_LONG packet carries target sys/comp, cmd=31010, action, magnitude, and seq."""
        rx_mav, sender = udp_pair
        t0 = 2000.0
        sender.send_command(CMD_CLIMB, now=t0)

        # Receive COMMAND_LONG
        cmd_msg = rx_mav.recv_match(type="COMMAND_LONG", blocking=True, timeout=2.0)
        assert cmd_msg is not None
        assert cmd_msg.target_system == TARGET_SYSTEM_ID  # 1
        assert cmd_msg.target_component == TARGET_COMPONENT_ID  # 191
        assert cmd_msg.command == MAV_CMD_USER_1  # 31010
        assert cmd_msg.confirmation == 0
        assert cmd_msg.param1 == float(CMD_CLIMB)  # 5.0
        assert cmd_msg.param2 == 0.5  # Climb step (+0.5m)
        assert cmd_msg.param7 == 1.0  # Sequence number

    def test_named_value_int_redundant_packet(self, udp_pair):
        """NAMED_VALUE_INT packet carries name=KEY_CMD and value=action_id."""
        rx_mav, sender = udp_pair
        t0 = 2000.0
        sender.send_command(CMD_FORWARD, now=t0)

        nvi_msg = rx_mav.recv_match(type="NAMED_VALUE_INT", blocking=True, timeout=2.0)
        assert nvi_msg is not None
        name_str = nvi_msg.name if isinstance(nvi_msg.name, str) else nvi_msg.name.decode("utf-8")
        assert name_str.rstrip("\x00") == "KEY_CMD"
        assert nvi_msg.value == int(CMD_FORWARD)

    def test_dynamic_stealth_toggle_transmission(self, udp_pair):
        """CMD_TOGGLE_STEALTH inverts state and transmits STEALTH_FLAG_ON/OFF in param2."""
        rx_mav, sender = udp_pair
        t0 = 3000.0

        # Toggle to Stealth Mode (ON)
        assert sender.stealth_mode is False
        sender.send_command(CMD_TOGGLE_STEALTH, now=t0)
        assert sender.stealth_mode is True

        # Drain until stealth COMMAND_LONG is found
        while True:
            cmd = rx_mav.recv_match(type="COMMAND_LONG", blocking=True, timeout=2.0)
            if cmd is not None and cmd.param1 == float(CMD_TOGGLE_STEALTH):
                break
        assert cmd.param2 == STEALTH_FLAG_ON  # 1.0

        # Toggle back to Test Mode (OFF)
        sender.send_command(CMD_TOGGLE_STEALTH, now=t0 + 0.5)
        assert sender.stealth_mode is False

        while True:
            cmd2 = rx_mav.recv_match(type="COMMAND_LONG", blocking=True, timeout=2.0)
            if cmd2 is not None and cmd2.param1 == float(CMD_TOGGLE_STEALTH):
                break
        assert cmd2.param2 == STEALTH_FLAG_OFF  # 0.0


# ==============================================================================
# 6. CONCURRENCY & NETWORK DROP RECOVERY TESTS
# ==============================================================================

class TestTeleopSenderResilience:
    """Validates thread safety under concurrent load and socket recovery."""

    def test_multi_threaded_command_dispatch(self):
        """Concurrent calls to send_command from multiple threads are thread-safe."""
        port = find_free_udp_port()
        sender = TeleopSender(target_url=f"udpout:127.0.0.1:{port}", auto_connect=True)

        errors = []

        def worker():
            try:
                for _ in range(15):
                    ok = sender.send_command(CMD_FORWARD, force=True)
                    if not ok:
                        errors.append("Send failed")
            except Exception as e:
                errors.append(str(e))

        threads = [threading.Thread(target=worker) for _ in range(6)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()

        assert len(errors) == 0
        assert sender.cmd_count >= 90
        sender.close()

    def test_socket_network_drop_auto_reconnect(self):
        """Sender recovers gracefully when underlying connection socket drops."""
        port = find_free_udp_port()
        sender = TeleopSender(target_url=f"udpout:127.0.0.1:{port}", auto_connect=True)

        # Simulate network drop by forcefully closing master socket
        sender.master.close()

        # send_command handles exception, resets connection, and re-establishes link
        ok = sender.send_command(CMD_STOP_HOVER, force=True)
        if not ok:
            ok = sender.send_command(CMD_STOP_HOVER, force=True)
        assert ok is True
        assert sender.is_connected is True
        sender.close()


# ==============================================================================
# 7. ARGUMENT PARSER & CLI TESTS
# ==============================================================================

class TestTeleopSenderCLI:
    """Validates CLI argument parsing and flags."""

    def test_arg_parser_defaults(self):
        """CLI arguments default correctly."""
        parser = build_arg_parser()
        args = parser.parse_args([])
        assert args.udp is None
        assert args.serial is None
        assert args.baud == TELEMETRY_RADIO_BAUD
        assert args.sysid == GCS_SYSID
        assert args.compid == GCS_COMPID
        assert args.target_sysid == TARGET_SYSTEM_ID
        assert args.target_compid == TARGET_COMPONENT_ID
        assert args.layout == "aviation"
        assert args.headless is False
        assert args.cheatsheet is False
        assert args.verbose is False

    def test_arg_parser_custom_flags(self):
        """Custom CLI flags are parsed accurately."""
        parser = build_arg_parser()
        args = parser.parse_args([
            "--udp", "192.168.1.100:14550",
            "--serial", "/dev/ttyUSB1",
            "--baud", "115200",
            "--layout", "vertical",
            "--headless",
            "-v",
        ])
        assert args.udp == "192.168.1.100:14550"
        assert args.serial == "/dev/ttyUSB1"
        assert args.baud == 115200
        assert args.layout == "vertical"
        assert args.headless is True
        assert args.verbose is True
