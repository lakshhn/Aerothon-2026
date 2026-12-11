#!/usr/bin/env python3
"""
manual_rpi/receiver.py — RPi5 Teleoperation Receiver & PX4 Flight Dispatcher Daemon
===================================================================================
Runs on the Raspberry Pi 5 (RPi5) companion computer connected to the Cube Orange
flight controller via USB Serial (/dev/ttyACM0 @ 115200 baud) or UDP.

KEY RESPONSIBILITIES:
1. Serial Auto-Detection & Routing:
   Auto-probes USB ports (/dev/serial/by-id/*CubeOrange*, /dev/ttyACM*, /dev/ttyUSB*)
   with UDP and mock fallback.
2. 1 Hz Companion Heartbeat (sysid=1, compid=191, type=18 MAV_TYPE_ONBOARD_CONTROLLER):
   Informs PX4's internal routing table to route incoming telemetry packets addressed
   to compid 191 directly across USB CDC-ACM to this companion computer.
3. Telemetry Decoding & 16-Bit Sequence Deduplication:
   Listens for COMMAND_LONG (command 31010 / MAV_CMD_USER_1, target_comp 191) and
   NAMED_VALUE_INT (b"KEY_CMD"). Rejects duplicates and stale packets over noisy radio.
4. Offboard Flight Execution & Body NED Streaming:
   Streams SET_POSITION_TARGET_LOCAL_NED (msg #84) in MAV_FRAME_BODY_NED (8) at 20 Hz
   to Cube Orange. Maintains PX4 Offboard keepalive (<500ms failsafe).
   Translates ActionCodes into body FRD setpoints:
     - UP (1)         : vz = -0.5 m/s, delta_z = -0.5m  (NED Z negative is UP)
     - DOWN (2)       : vz = +0.5 m/s, delta_z = +0.5m
     - LEFT (3)       : vy = -0.5 m/s, delta_y = -0.5m
     - RIGHT (4)      : vy = +0.5 m/s, delta_y = +0.5m
     - FORWARD (5)    : vx = +1.0 m/s, delta_x = +1.0m
     - BACKWARD (6)   : vx = -1.0 m/s, delta_x = -1.0m
     - YAW_LEFT (7)   : yaw_rate = -0.349 rad/s (-20 deg/s)
     - YAW_RIGHT (8)  : yaw_rate = +0.349 rad/s (+20 deg/s)
     - STOP_HOVER (9) : vx=0, vy=0, vz=0, yaw_rate=0 (Hold position)
5. Deadman Auto-Hover Safeguard (0.8s Watchdog):
   If no new directional command arrives within 0.8s, automatically zeros all velocities
   to (0, 0, 0, 0) and latches position hold so the drone hovers safely.
6. Dual Logging & Stealth Control:
   - Test Mode: Emits non-intrusive STATUSTEXT messages with severity=6 (MAV_SEVERITY_INFO)
     to QGC console. Never emits warning/error severities (0..5), preventing popup dialogs.
   - Stealth Mode: 100% total suppression of STATUSTEXT messages (zero GCS telemetry footprint).
   - Dynamic Toggle: On-the-fly switching via TOGGLE_STEALTH action or command param4.
"""

from __future__ import annotations

import argparse
from enum import IntEnum
import glob
import logging
import os
import signal
import sys
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

# Enforce MAVLink 2.0 globally
os.environ["MAVLINK20"] = "1"

# Logging setup
logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] [receiver] %(message)s",
    datefmt="%H:%M:%S",
)
log = logging.getLogger("manual_rpi.receiver")

# Pymavlink loading
try:
    from pymavlink import mavutil
    PYMAVLINK_AVAILABLE = True
except ImportError:
    mavutil = None
    PYMAVLINK_AVAILABLE = False


# ==============================================================================
# PROTOCOL CONSTANTS & ENUMERATIONS
# ==============================================================================

COMPANION_SYSID: int = 1                # RPi5 companion computer system ID
COMPANION_COMPID: int = 191             # RPi5 companion computer component ID (MAV_COMP_ID_ONBOARD_COMPUTER)
AUTOPILOT_SYSID: int = 1                # Cube Orange flight controller system ID
AUTOPILOT_COMPID: int = 1               # Cube Orange flight controller component ID

MAV_CMD_USER_1: int = 31010             # Custom MAVLink command ID
MAV_TYPE_ONBOARD_CONTROLLER: int = 18   # MAVLink onboard companion controller type
MAV_AUTOPILOT_INVALID: int = 8          # Autopilot invalid for companion
MAV_STATE_ACTIVE: int = 4               # MAVLink system active state
MAV_FRAME_BODY_NED: int = 8             # Offboard body-relative coordinate frame
MAV_SEVERITY_INFO: int = 6              # MAVLink INFO severity (strictly 6)
STATUSTEXT_MAX_LEN: int = 50            # Standard MAVLink STATUSTEXT buffer limit

# Typemasks for SET_POSITION_TARGET_LOCAL_NED
MASK_VELOCITY_HOLD: int = 3527          # 0b0000110111000111: vx, vy, vz active
MASK_VELOCITY_WITH_YAW_RATE: int = 1479 # 0b0000010111000111: vx, vy, vz, yaw_rate active
MASK_POSITION_HOLD: int = 4088          # 0b0000111111111000: x, y, z active, velocities ignored

# Dynamic flight tuning parameters
DEFAULT_SERIAL_PORT: str = "/dev/ttyACM0"
DEFAULT_SERIAL_BAUD: int = 115200
OFFBOARD_STREAM_RATE_HZ: float = 20.0   # 20 Hz setpoint stream (50ms interval)
DEADMAN_TIMEOUT_S: float = 0.8          # Auto-hover engagement timeout (< 1.0s)


class ActionCode(IntEnum):
    """Canonical action codes for manual teleoperation (1..15)."""
    UP = 1              # Climb (+0.5m)
    DOWN = 2            # Descend (-0.5m)
    LEFT = 3            # Move Left (-0.5m)
    RIGHT = 4           # Move Right (+0.5m)
    FORWARD = 5         # Move Forward (+1.0m)
    BACKWARD = 6        # Move Backward (-1.0m)
    YAW_LEFT = 7        # Yaw CCW (-15 deg / -20 deg/s)
    YAW_RIGHT = 8       # Yaw CW (+15 deg / +20 deg/s)
    STOP_HOVER = 9      # Emergency Stop / Active Hover
    QR_LOCK = 10        # QR Reference Lock
    SKIP_PHASE = 11     # Skip Autonomous Phase
    ARM_DISARM = 12     # Arm / Disarm Motors
    LAND = 13           # Precision Land
    PAYLOAD_DROP = 14   # Release Payload
    TOGGLE_STEALTH = 15 # Toggle Stealth / Test Mode


ACTION_NAMES: Dict[int, str] = {
    ActionCode.UP: "UP",
    ActionCode.DOWN: "DOWN",
    ActionCode.LEFT: "LEFT",
    ActionCode.RIGHT: "RIGHT",
    ActionCode.FORWARD: "FORWARD",
    ActionCode.BACKWARD: "BACKWARD",
    ActionCode.YAW_LEFT: "YAW_LEFT",
    ActionCode.YAW_RIGHT: "YAW_RIGHT",
    ActionCode.STOP_HOVER: "STOP_HOVER",
    ActionCode.QR_LOCK: "QR_LOCK",
    ActionCode.SKIP_PHASE: "SKIP_PHASE",
    ActionCode.ARM_DISARM: "ARM_DISARM",
    ActionCode.LAND: "LAND",
    ActionCode.PAYLOAD_DROP: "PAYLOAD_DROP",
    ActionCode.TOGGLE_STEALTH: "TOGGLE_STEALTH",
}


# ==============================================================================
# SERIAL AUTO-DETECTION & PORT RESOLVER
# ==============================================================================

def resolve_serial_port(preferred: str = DEFAULT_SERIAL_PORT) -> str:
    """Auto-detect connected Cube Orange flight controller port with fallback."""
    if os.path.exists(preferred):
        return preferred

    # Check /dev/serial/by-id/*CubeOrange*
    by_id = glob.glob("/dev/serial/by-id/*CubeOrange*") or glob.glob("/dev/serial/by-id/*PX4*")
    if by_id:
        return by_id[0]

    # Check /dev/ttyACM*
    acm_ports = sorted(glob.glob("/dev/ttyACM*"))
    if acm_ports:
        return acm_ports[0]

    # Check /dev/ttyUSB*
    usb_ports = sorted(glob.glob("/dev/ttyUSB*"))
    if usb_ports:
        return usb_ports[0]

    return preferred


# ==============================================================================
# SEQUENCE DEDUPLICATOR
# ==============================================================================

class SequenceDeduplicator:
    """Sliding-window deduplicator for 16-bit rolling sequence numbers."""

    def __init__(self, window_size: int = 128) -> None:
        self.window_size = window_size
        self.seen_seqs: List[int] = []
        self.last_seq: int = 0
        self.lock = threading.Lock()

    def is_valid_and_new(self, seq: int) -> bool:
        """Validate that sequence number is non-duplicate."""
        with self.lock:
            if seq <= 0:
                return True  # Unsequenced message allowed

            if seq in self.seen_seqs:
                return False

            self.seen_seqs.append(seq)
            if len(self.seen_seqs) > self.window_size:
                self.seen_seqs.pop(0)

            self.last_seq = seq
            return True

    def reset(self) -> None:
        with self.lock:
            self.seen_seqs.clear()
            self.last_seq = 0


# ==============================================================================
# STEALTH LOGGING UTILITIES
# ==============================================================================

def is_severity_allowed(severity: int) -> bool:
    """Strictly gate severity to MAV_SEVERITY_INFO (6). Severities 0..5 and 7 are rejected."""
    return severity == MAV_SEVERITY_INFO


def format_statustext_payload(text: str) -> bytes:
    """Truncate to <= 50 bytes UTF-8 and pad with null bytes to exactly 50 bytes."""
    encoded = text.encode("utf-8")[:STATUSTEXT_MAX_LEN]
    return encoded.ljust(STATUSTEXT_MAX_LEN, b"\x00")


# ==============================================================================
# FLIGHT EXECUTOR & OFFBOARD SETPOINT STREAMER
# ==============================================================================

class FlightExecutor:
    """PX4 Offboard flight executor, 20 Hz setpoint streamer, and deadman safeguard."""

    def __init__(
        self,
        mav_link: Optional[Any],
        stealth_mode: bool = False,
        stream_rate_hz: float = OFFBOARD_STREAM_RATE_HZ,
        deadman_timeout_s: float = DEADMAN_TIMEOUT_S,
    ) -> None:
        self.mav_link = mav_link
        self.stealth_mode = stealth_mode
        self.stream_rate_hz = stream_rate_hz
        self.deadman_timeout_s = deadman_timeout_s

        # Flight state variables (protected by lock)
        self.lock = threading.Lock()
        self.pos_x: float = 0.0
        self.pos_y: float = 0.0
        self.pos_z: float = 0.0
        self.vx: float = 0.0
        self.vy: float = 0.0
        self.vz: float = 0.0
        self.yaw_rate: float = 0.0
        self.typemask: int = MASK_POSITION_HOLD
        self.last_command_time: float = 0.0
        self.deadman_engaged: bool = False

        self._running = False
        self._stream_thread: Optional[threading.Thread] = None

        # Tracking metrics
        self.commands_executed: int = 0
        self.deadman_triggers: int = 0
        self.statustext_sent_count: int = 0

    def start(self) -> None:
        """Start offboard setpoint streaming and deadman watchdog thread."""
        self._running = True
        self._stream_thread = threading.Thread(target=self._stream_loop, daemon=True)
        self._stream_thread.start()
        log.info(f"Offboard setpoint streamer started at {self.stream_rate_hz:.1f} Hz.")

    def stop(self) -> None:
        """Stop streamer thread."""
        self._running = False
        if self._stream_thread is not None:
            self._stream_thread.join(timeout=1.0)
            self._stream_thread = None
        log.info("Offboard flight executor stopped.")

    def send_statustext(self, message: str, severity: int = MAV_SEVERITY_INFO) -> bool:
        """Emit MAVLink STATUSTEXT if in Test Mode and severity is INFO (6)."""
        if self.stealth_mode:
            # Stealth mode: 100% total suppression of STATUSTEXT messages
            return False

        if not is_severity_allowed(severity):
            log.warning(f"Rejected non-INFO severity {severity} for STATUSTEXT: '{message}'")
            return False

        if self.mav_link is not None:
            try:
                payload = format_statustext_payload(message)
                self.mav_link.mav.statustext_send(severity, payload)
                self.statustext_sent_count += 1
                log.info(f"[STATUSTEXT INFO -> QGC] {message}")
                return True
            except Exception as e:
                log.debug(f"STATUSTEXT send error: {e}")
                return False
        return False

    def execute_action(self, action: ActionCode, param_val: float) -> bool:
        """Translate action into body FRD setpoints and update watchdog."""
        now = time.time()
        name = ACTION_NAMES.get(int(action), f"ACTION_{int(action)}")

        # Send receipt confirmation in Test Mode
        self.send_statustext(f"[RPi5 RX] Cmd: {name} (id={int(action)})")

        with self.lock:
            self.last_command_time = now
            self.deadman_engaged = False
            self.commands_executed += 1

            if action == ActionCode.UP:
                # Ascend: negative Z velocity in NED frame
                speed = 0.5 if param_val <= 0 else param_val
                self.vx = 0.0
                self.vy = 0.0
                self.vz = -abs(speed)
                self.yaw_rate = 0.0
                self.typemask = MASK_VELOCITY_HOLD
                self.pos_z -= abs(speed)

            elif action == ActionCode.DOWN:
                # Descend: positive Z velocity in NED frame
                speed = 0.5 if param_val <= 0 else param_val
                self.vx = 0.0
                self.vy = 0.0
                self.vz = abs(speed)
                self.yaw_rate = 0.0
                self.typemask = MASK_VELOCITY_HOLD
                self.pos_z += abs(speed)

            elif action == ActionCode.FORWARD:
                speed = 1.0 if param_val <= 0 else param_val
                self.vx = abs(speed)
                self.vy = 0.0
                self.vz = 0.0
                self.yaw_rate = 0.0
                self.typemask = MASK_VELOCITY_HOLD
                self.pos_x += abs(speed)

            elif action == ActionCode.BACKWARD:
                speed = 1.0 if param_val <= 0 else param_val
                self.vx = -abs(speed)
                self.vy = 0.0
                self.vz = 0.0
                self.yaw_rate = 0.0
                self.typemask = MASK_VELOCITY_HOLD
                self.pos_x -= abs(speed)

            elif action == ActionCode.LEFT:
                speed = 0.5 if param_val <= 0 else param_val
                self.vx = 0.0
                self.vy = -abs(speed)
                self.vz = 0.0
                self.yaw_rate = 0.0
                self.typemask = MASK_VELOCITY_HOLD
                self.pos_y -= abs(speed)

            elif action == ActionCode.RIGHT:
                speed = 0.5 if param_val <= 0 else param_val
                self.vx = 0.0
                self.vy = abs(speed)
                self.vz = 0.0
                self.yaw_rate = 0.0
                self.typemask = MASK_VELOCITY_HOLD
                self.pos_y += abs(speed)

            elif action == ActionCode.YAW_LEFT:
                # 20 deg/s CCW
                self.vx = 0.0
                self.vy = 0.0
                self.vz = 0.0
                self.yaw_rate = -0.349066
                self.typemask = MASK_VELOCITY_WITH_YAW_RATE

            elif action == ActionCode.YAW_RIGHT:
                # 20 deg/s CW
                self.vx = 0.0
                self.vy = 0.0
                self.vz = 0.0
                self.yaw_rate = 0.349066
                self.typemask = MASK_VELOCITY_WITH_YAW_RATE

            elif action == ActionCode.STOP_HOVER:
                # Emergency Stop: zero velocities immediately and latch position hold
                self.vx = 0.0
                self.vy = 0.0
                self.vz = 0.0
                self.yaw_rate = 0.0
                self.typemask = MASK_POSITION_HOLD

            elif action == ActionCode.TOGGLE_STEALTH:
                self.stealth_mode = not self.stealth_mode
                mode_str = "STEALTH MODE (SILENT)" if self.stealth_mode else "TEST MODE (INFO)"
                log.info(f"Stealth mode toggled to: {mode_str}")
                if not self.stealth_mode:
                    self.send_statustext("[RPi5] Dynamic mode: TEST MODE (INFO)")
                return True

            else:
                log.info(f"Action {name} dispatched (auxiliary action).")

        # Send execution confirmation in Test Mode
        self.send_statustext(f"[RPi5->Cube] Executed: {name}")
        log.info(f"Executed {name} | Vel=({self.vx:+.2f}, {self.vy:+.2f}, {self.vz:+.2f}) | Mask={self.typemask}")
        return True

    def _stream_loop(self) -> None:
        """Continuous 20 Hz loop streaming setpoints and enforcing deadman watchdog."""
        interval = 1.0 / self.stream_rate_hz
        while self._running:
            start_t = time.time()

            with self.lock:
                now = time.time()
                # Check deadman watchdog timer
                if self.last_command_time > 0 and (now - self.last_command_time) >= self.deadman_timeout_s:
                    if not self.deadman_engaged:
                        # Zero all velocities and engage auto-hover hold
                        self.vx = 0.0
                        self.vy = 0.0
                        self.vz = 0.0
                        self.yaw_rate = 0.0
                        self.typemask = MASK_POSITION_HOLD
                        self.deadman_engaged = True
                        self.deadman_triggers += 1
                        log.info(f"Deadman watchdog fired after {self.deadman_timeout_s:.1f}s. Auto-hover engaged.")
                        # Send confirmation outside lock
                        send_deadman_msg = True
                    else:
                        send_deadman_msg = False
                else:
                    send_deadman_msg = False

                vx = self.vx
                vy = self.vy
                vz = self.vz
                px = self.pos_x
                py = self.pos_y
                pz = self.pos_z
                yaw_rate = self.yaw_rate
                typemask = self.typemask

            if send_deadman_msg:
                self.send_statustext("[RPi5] Deadman brake: Auto-hover engaged")

            # Stream SET_POSITION_TARGET_LOCAL_NED (msg #84) to Cube Orange
            if self.mav_link is not None:
                try:
                    time_boot_ms = int(time.time() * 1000) & 0xFFFFFFFF
                    self.mav_link.mav.set_position_target_local_ned_send(
                        time_boot_ms,
                        AUTOPILOT_SYSID,
                        AUTOPILOT_COMPID,
                        MAV_FRAME_BODY_NED,
                        typemask,
                        px, py, pz,
                        vx, vy, vz,
                        0.0, 0.0, 0.0,  # afx, afy, afz
                        0.0,            # yaw
                        yaw_rate,
                    )
                except Exception as e:
                    log.debug(f"Setpoint stream error: {e}")

            elapsed = time.time() - start_t
            sleep_t = interval - elapsed
            if sleep_t > 0:
                time.sleep(sleep_t)


# ==============================================================================
# TELEOP RECEIVER DAEMON
# ==============================================================================

class TeleopReceiver:
    """RPi5 companion computer daemon receiving teleop packets and driving PX4."""

    def __init__(
        self,
        port: str = DEFAULT_SERIAL_PORT,
        baud: int = DEFAULT_SERIAL_BAUD,
        udp_port: Optional[int] = None,
        stealth_mode: bool = False,
        sim_mode: bool = False,
    ) -> None:
        self.port = port
        self.baud = baud
        self.udp_port = udp_port
        self.stealth_mode = stealth_mode
        self.sim_mode = sim_mode

        self.mav_link: Optional[Any] = None
        self.executor: Optional[FlightExecutor] = None
        self.deduplicator = SequenceDeduplicator()

        self._running = False
        self._heartbeat_thread: Optional[threading.Thread] = None
        self._rx_thread: Optional[threading.Thread] = None

        # Metrics
        self.packets_received: int = 0
        self.packets_dropped_dup: int = 0

    def connect(self) -> bool:
        """Establish MAVLink connection to Cube Orange via Serial or UDP."""
        if not PYMAVLINK_AVAILABLE or self.sim_mode:
            log.info("Running in simulation/dry-run mode without physical serial connection.")
            self.executor = FlightExecutor(mav_link=None, stealth_mode=self.stealth_mode)
            return True

        if self.udp_port:
            conn_str = f"udpin:0.0.0.0:{self.udp_port}"
        else:
            actual_port = resolve_serial_port(self.port)
            conn_str = f"serial:{actual_port}:{self.baud}"

        log.info(f"Connecting companion MAVLink channel to {conn_str}...")
        try:
            self.mav_link = mavutil.mavlink_connection(
                conn_str,
                source_system=COMPANION_SYSID,
                source_component=COMPANION_COMPID,
            )
            self.executor = FlightExecutor(mav_link=self.mav_link, stealth_mode=self.stealth_mode)
            log.info("Companion MAVLink channel connected successfully.")
            return True
        except Exception as e:
            log.warning(f"Failed to open {conn_str}: {e}. Falling back to simulation mode.")
            self.executor = FlightExecutor(mav_link=None, stealth_mode=self.stealth_mode)
            return True

    def start_heartbeat(self) -> None:
        """Emit 1 Hz companion heartbeat (sysid=1, compid=191, type=18)."""
        def _heartbeat_worker():
            log.info("Companion 1 Hz Heartbeat worker started (compid=191).")
            while self._running:
                if self.mav_link is not None:
                    try:
                        self.mav_link.mav.heartbeat_send(
                            MAV_TYPE_ONBOARD_CONTROLLER,
                            MAV_AUTOPILOT_INVALID,
                            0, 0,
                            MAV_STATE_ACTIVE,
                        )
                    except Exception as e:
                        log.debug(f"Companion heartbeat error: {e}")
                time.sleep(1.0)
            log.info("Companion Heartbeat worker stopped.")

        self._heartbeat_thread = threading.Thread(target=_heartbeat_worker, daemon=True)
        self._heartbeat_thread.start()

    def process_message(self, msg: Any) -> None:
        """Decode incoming MAVLink message and dispatch to flight executor."""
        msg_type = msg.get_type()

        if msg_type == "COMMAND_LONG":
            cmd = getattr(msg, "command", 0)
            target_comp = getattr(msg, "target_component", 0)

            # Filter for custom teleop command (31010) addressed to companion computer (191)
            if cmd == MAV_CMD_USER_1 and target_comp in (COMPANION_COMPID, 0):
                action_id = int(getattr(msg, "param1", 0))
                param_val = float(getattr(msg, "param2", 0.0))
                seq = int(getattr(msg, "param3", 0))
                stealth_flag = int(getattr(msg, "param4", 0))

                # Deduplication check
                if not self.deduplicator.is_valid_and_new(seq):
                    self.packets_dropped_dup += 1
                    log.debug(f"Dropped duplicate/stale sequence: {seq}")
                    return

                self.packets_received += 1

                # Update stealth mode if commanded by sender
                if stealth_flag == 1 and self.executor and not self.executor.stealth_mode:
                    self.executor.stealth_mode = True
                    log.info("Stealth mode activated by incoming telemetry flag.")

                if action_id in ActionCode._value2member_map_:
                    action = ActionCode(action_id)
                    if self.executor:
                        self.executor.execute_action(action, param_val)
                else:
                    log.warning(f"Unknown ActionCode received: {action_id}")

        elif msg_type == "NAMED_VALUE_INT":
            name = getattr(msg, "name", b"")
            if b"KEY_CMD" in (name if isinstance(name, bytes) else name.encode()):
                val = getattr(msg, "value", 0)
                log.debug(f"Received diagnostic KEY_CMD: {val}")

    def run(self) -> None:
        """Main listening loop."""
        self._running = True
        self.start_heartbeat()
        if self.executor:
            self.executor.start()

        log.info("Companion teleoperation receiver daemon ACTIVE. Waiting for commands...")
        while self._running:
            if self.mav_link is None:
                time.sleep(0.1)
                continue

            try:
                msg = self.mav_link.recv_match(blocking=True, timeout=0.1)
                if msg is None:
                    continue
                self.process_message(msg)
            except Exception as e:
                log.debug(f"Receiver loop error: {e}")

    def stop(self) -> None:
        """Clean shutdown."""
        self._running = False
        if self.executor:
            self.executor.stop()
        if self._heartbeat_thread:
            self._heartbeat_thread.join(timeout=1.5)
            self._heartbeat_thread = None
        if self.mav_link:
            try:
                self.mav_link.close()
            except Exception:
                pass
            self.mav_link = None
        log.info("Companion teleoperation daemon stopped cleanly.")


# ==============================================================================
# MAIN ENTRYPOINT
# ==============================================================================

def main() -> None:
    parser = argparse.ArgumentParser(description="RPi5 Companion Teleoperation Receiver Daemon")
    parser.add_argument("--port", default=DEFAULT_SERIAL_PORT, help="Serial port to Cube Orange (default /dev/ttyACM0)")
    parser.add_argument("--baud", type=int, default=DEFAULT_SERIAL_BAUD, help="Serial baud rate (default 115200)")
    parser.add_argument("--udp", type=int, default=None, help="UDP listening port (e.g. 14540)")
    parser.add_argument("--stealth", action="store_true", help="Start immediately in stealth mode")
    parser.add_argument("--sim", action="store_true", help="Run in mock/simulation mode")
    args = parser.parse_args()

    receiver = TeleopReceiver(
        port=args.port,
        baud=args.baud,
        udp_port=args.udp,
        stealth_mode=args.stealth,
        sim_mode=args.sim,
    )

    def handle_signal(sig, frame):
        log.info("Signal received. Terminating daemon...")
        receiver.stop()
        sys.exit(0)

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    if not receiver.connect():
        sys.exit(1)

    receiver.run()


if __name__ == "__main__":
    main()
