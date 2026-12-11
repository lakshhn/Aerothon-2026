"""
manual_rpi/flight_executor.py — PX4 Offboard Flight Executor & Deadman Braking Engine
====================================================================================
Subsystem R2 & R3: Onboard Flight Setpoint Streamer & Safeguard Controller.

Features:
- Streams SET_POSITION_TARGET_LOCAL_NED (msg #84) in MAV_FRAME_BODY_NED (8) at 20 Hz
  (OFFBOARD_STREAM_RATE_HZ = 20.0) to maintain PX4 Offboard mode keepalive (<0.5s failsafe).
- Translates discrete ActionCode nudges (1..15) into metric body FRD velocities & offsets:
    * Forward (+1.0m, vx=+1.0 m/s)
    * Backward (-1.0m, vx=-1.0 m/s)
    * Left (-0.5m, vy=-0.5 m/s)
    * Right (+0.5m, vy=+0.5 m/s)
    * Climb (+0.5m alt, vz=-0.5 m/s in NED Z)
    * Descend (-0.5m alt, vz=+0.5 m/s in NED Z)
    * Yaw Left (-15 deg, yaw_rate=-20 deg/s / -0.349066 rad/s)
    * Yaw Right (+15 deg, yaw_rate=+20 deg/s / +0.349066 rad/s)
    * Stop / Hover (vx=0, vy=0, vz=0, yaw_rate=0, latches position hold)
- Dynamic typemask control:
    * MASK_VELOCITY_HOLD (3527) during translational motion (vx, vy, vz active).
    * MASK_VELOCITY_WITH_YAW_RATE (1479) during yaw rotation (vx, vy, vz, yaw_rate active).
    * MASK_POSITION_HOLD (4088) during hover / position hold (x, y, z active, velocities ignored).
- Asynchronous Deadman auto-hover watchdog timer running at 20 Hz (0.05s poll interval):
    * If directional commands cease for DEADMAN_TIMEOUT_S (0.8s, strictly < 1.0s),
      automatically zeros all velocities (0, 0, 0, 0) and transitions to MASK_POSITION_HOLD.
- Emergency Stop (CMD_STOP_HOVER = 9):
    * Immediately halts motion, zeros velocity setpoints, and latches position hold with zero delay.
- Dynamic Logging & Stealth Control:
    * In Test Mode: Emits STATUSTEXT with severity=MAV_SEVERITY_INFO (6) on command receipt,
      execution, and auto-hover engagement.
    * In Stealth Mode: Completely suppresses all STATUSTEXT messages for zero GCS telemetry footprint.
    * Dynamic on-the-fly toggling via CMD_TOGGLE_STEALTH (15).
"""

from __future__ import annotations

import logging
import os
import socket
import threading
import time
from typing import Any, Callable, Optional, Tuple

# Enforce MAVLink 2.0
os.environ["MAVLINK20"] = "1"

from pymavlink.dialects.v20 import common as mavlink2

try:
    from .config import (
        ACTION_NAMES,
        COMPANION_COMPID,
        COMPANION_SYSID,
        CUBE_COMPID,
        DEADMAN_TIMEOUT_S,
        MASK_POSITION_HOLD,
        MASK_VELOCITY_HOLD,
        MASK_VELOCITY_WITH_YAW_RATE,
        MAV_AUTOPILOT_INVALID,
        MAV_FRAME_BODY_NED,
        MAV_SEVERITY_INFO,
        MAV_STATE_ACTIVE,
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
        format_statustext,
    )
    from .stealth_logging import (
        StealthLogController,
        StealthLogManager,
        format_statustext_payload,
    )
except ImportError:
    import sys
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from config import (
        ACTION_NAMES,
        COMPANION_COMPID,
        COMPANION_SYSID,
        CUBE_COMPID,
        DEADMAN_TIMEOUT_S,
        MASK_POSITION_HOLD,
        MASK_VELOCITY_HOLD,
        MASK_VELOCITY_WITH_YAW_RATE,
        MAV_AUTOPILOT_INVALID,
        MAV_FRAME_BODY_NED,
        MAV_SEVERITY_INFO,
        MAV_STATE_ACTIVE,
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
        format_statustext,
    )
    from stealth_logging import (
        StealthLogController,
        StealthLogManager,
        format_statustext_payload,
    )

log = logging.getLogger("manual_rpi.flight_executor")


class FlightExecutor:
    """PX4 Offboard setpoint streaming engine and deadman braking watchdog.

    Maintains real flight controller offboard state, executes metric nudges,
    controls typemasks, manages deadman auto-hover timer, and implements
    dynamic stealth logging.
    """

    def __init__(
        self,
        px4_target: Optional[Tuple[str, int]] = None,
        qgc_target: Optional[Tuple[str, int]] = None,
        mav_connection: Optional[Any] = None,
        stealth_enabled: bool = False,
        stream_rate_hz: float = OFFBOARD_STREAM_RATE_HZ,
        deadman_timeout_s: float = DEADMAN_TIMEOUT_S,
        log_callback: Optional[Callable[[str, int], None]] = None,
        emit_heartbeat: bool = True,
        target_system: int = TARGET_SYSTEM_ID,
        target_component: int = CUBE_COMPID,
        stealth_logger: Optional[StealthLogController] = None,
    ) -> None:
        """Initialize the FlightExecutor.

        Args:
            px4_target: (host, port) tuple to stream setpoints to over UDP.
            qgc_target: (host, port) tuple to stream STATUSTEXT logs to over UDP.
            mav_connection: Optional pymavlink connection object.
            stealth_enabled: True to start in stealth mode (suppress STATUSTEXT).
            stream_rate_hz: Offboard setpoint stream frequency (default 20.0 Hz).
            deadman_timeout_s: Inactivity timeout before auto-hover braking (default 0.8s).
            log_callback: Optional callback receiving (text, severity) on log events.
            emit_heartbeat: True to emit 1 Hz companion heartbeat in streamer loop.
            target_system: PX4 target system ID (default 1).
            target_component: PX4 autopilot component ID (default 1).
            stealth_logger: Optional injected StealthLogController instance.
        """
        self._px4_target: Optional[Tuple[str, int]] = px4_target
        self._qgc_target: Optional[Tuple[str, int]] = qgc_target
        self._mav_connection: Optional[Any] = mav_connection
        self.stream_rate_hz: float = float(stream_rate_hz)
        self.stream_interval_s: float = 1.0 / self.stream_rate_hz
        self.deadman_timeout_s: float = float(deadman_timeout_s)
        self.emit_heartbeat: bool = emit_heartbeat
        self.target_system: int = target_system
        self.target_component: int = target_component

        # Internal MAVLink encoder
        self.mav = mavlink2.MAVLink(
            None,
            srcSystem=COMPANION_SYSID,
            srcComponent=COMPANION_COMPID,
        )

        # Thread synchronization & lifecycle
        self._lock = threading.RLock()
        self.running: bool = False
        self.stream_thread: Optional[threading.Thread] = None
        self.sock: Optional[socket.socket] = None
        self._owns_sock: bool = False

        # Encapsulated StealthLogController
        self.logger: StealthLogController = stealth_logger or StealthLogController(
            stealth_enabled=stealth_enabled,
            qgc_target=qgc_target,
            mav_connection=mav_connection,
            log_callback=log_callback,
            action_names=ACTION_NAMES,
            sock=self.sock,
        )

        # Flight state variables (FRD body frame)
        self.current_vx: float = 0.0
        self.current_vy: float = 0.0
        self.current_vz: float = 0.0
        self.current_yaw_rate: float = 0.0
        self.current_type_mask: int = MASK_POSITION_HOLD
        self.is_deadman_braked: bool = True
        self.last_nudge_time: float = 0.0

        # Latched position setpoint (m) for position hold
        self.hold_x: float = 0.0
        self.hold_y: float = 0.0
        self.hold_z: float = 0.0

        # Statistics
        self.sent_setpoints_count: int = 0
        self.sent_heartbeats_count: int = 0
        self.executed_commands_count: int = 0

    # --------------------------------------------------------------------------
    # Backward Compatibility Properties for Logger Integration
    # --------------------------------------------------------------------------

    @property
    def stealth_enabled(self) -> bool:
        """Dynamic stealth mode status."""
        return self.logger.stealth_enabled

    @stealth_enabled.setter
    def stealth_enabled(self, val: bool) -> None:
        self.logger.stealth_enabled = bool(val)

    @property
    def log_callback(self) -> Optional[Callable[[str, int], None]]:
        """Log event callback hook."""
        return self.logger.log_callback

    @log_callback.setter
    def log_callback(self, val: Optional[Callable[[str, int], None]]) -> None:
        self.logger.log_callback = val

    @property
    def mav_connection(self) -> Optional[Any]:
        """Active MAVLink master connection."""
        return self._mav_connection

    @mav_connection.setter
    def mav_connection(self, val: Optional[Any]) -> None:
        self._mav_connection = val
        if hasattr(self, "logger") and self.logger is not None:
            self.logger.mav_connection = val

    @property
    def qgc_target(self) -> Optional[Tuple[str, int]]:
        """QGC UDP target endpoint."""
        return self._qgc_target

    @qgc_target.setter
    def qgc_target(self, val: Optional[Tuple[str, int]]) -> None:
        self._qgc_target = val
        if hasattr(self, "logger") and self.logger is not None:
            self.logger.set_qgc_target(val)

    @property
    def px4_target(self) -> Optional[Tuple[str, int]]:
        """PX4 UDP target endpoint."""
        return self._px4_target

    @px4_target.setter
    def px4_target(self, val: Optional[Tuple[str, int]]) -> None:
        self._px4_target = val

    def start(self) -> None:
        """Start the 20 Hz offboard setpoint streaming and deadman watchdog loop."""
        with self._lock:
            if self.running:
                return

            # Open local UDP socket if target addresses are specified and no socket provided
            if (self.px4_target is not None or self.qgc_target is not None) and self.sock is None:
                self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self._owns_sock = True
                if self.logger._sock is None:
                    self.logger._sock = self.sock

            self.running = True
            self.stream_thread = threading.Thread(
                target=self._stream_loop,
                name="FlightExecutor_Stream",
                daemon=True,
            )
            self.stream_thread.start()
            log.info("FlightExecutor started at %.1f Hz (deadman=%.2fs, stealth=%s)",
                     self.stream_rate_hz, self.deadman_timeout_s, self.stealth_enabled)

    def stop(self) -> None:
        """Stop the streaming loop and release resources."""
        with self._lock:
            if not self.running:
                return
            self.running = False

        if self.stream_thread and self.stream_thread.is_alive():
            self.stream_thread.join(timeout=1.5)
            self.stream_thread = None

        if hasattr(self, "logger") and self.logger is not None:
            self.logger.close()

        if self._owns_sock and self.sock:
            try:
                self.sock.close()
            except Exception as exc:
                log.debug("Error closing socket: %s", exc)
            self.sock = None
            self._owns_sock = False

        log.info("FlightExecutor stopped successfully.")

    def process_command(self, action_id: int, param2: float = 0.0) -> None:
        """Process an incoming teleoperation command according to protocol contracts.

        Args:
            action_id: Canonical command ActionCode (1..15).
            param2: Optional parameter (magnitude or stealth toggle flag).
        """
        self.process_action(action_id, param2)

    def process_action(self, action_id: int, param2: float = 0.0) -> None:
        """Translate action into metric velocities, typemask, and deadman states."""
        t_now = time.monotonic()
        action_name = ACTION_NAMES.get(action_id, f"UNKNOWN_{action_id}")

        with self._lock:
            # 1. Handle Dynamic Stealth Toggle first
            if action_id == ActionCode.CMD_TOGGLE_STEALTH:
                self.logger.handle_command(param2)
                self.executed_commands_count += 1
                return

            # 2. Emit RX confirmation log in Test Mode
            self.logger.log_rx(action_id, action_name)

            # 3. Translate Action Code to Body FRD / NED Dynamics & Typemask
            if action_id == ActionCode.CMD_CLIMB:
                self.current_vx = 0.0
                self.current_vy = 0.0
                self.current_vz = VELOCITY_CLIMB_Z
                self.current_yaw_rate = 0.0
                self.current_type_mask = MASK_VELOCITY_HOLD
                self.is_deadman_braked = False
                self.last_nudge_time = t_now

            elif action_id == ActionCode.CMD_DESCEND:
                self.current_vx = 0.0
                self.current_vy = 0.0
                self.current_vz = VELOCITY_DESCEND_Z
                self.current_yaw_rate = 0.0
                self.current_type_mask = MASK_VELOCITY_HOLD
                self.is_deadman_braked = False
                self.last_nudge_time = t_now

            elif action_id == ActionCode.CMD_FORWARD:
                self.current_vx = VELOCITY_FORWARD_X
                self.current_vy = 0.0
                self.current_vz = 0.0
                self.current_yaw_rate = 0.0
                self.current_type_mask = MASK_VELOCITY_HOLD
                self.is_deadman_braked = False
                self.last_nudge_time = t_now

            elif action_id == ActionCode.CMD_BACKWARD:
                self.current_vx = VELOCITY_BACKWARD_X
                self.current_vy = 0.0
                self.current_vz = 0.0
                self.current_yaw_rate = 0.0
                self.current_type_mask = MASK_VELOCITY_HOLD
                self.is_deadman_braked = False
                self.last_nudge_time = t_now

            elif action_id == ActionCode.CMD_LEFT:
                self.current_vx = 0.0
                self.current_vy = VELOCITY_LEFT_Y
                self.current_vz = 0.0
                self.current_yaw_rate = 0.0
                self.current_type_mask = MASK_VELOCITY_HOLD
                self.is_deadman_braked = False
                self.last_nudge_time = t_now

            elif action_id == ActionCode.CMD_RIGHT:
                self.current_vx = 0.0
                self.current_vy = VELOCITY_RIGHT_Y
                self.current_vz = 0.0
                self.current_yaw_rate = 0.0
                self.current_type_mask = MASK_VELOCITY_HOLD
                self.is_deadman_braked = False
                self.last_nudge_time = t_now

            elif action_id == ActionCode.CMD_YAW_LEFT:
                self.current_vx = 0.0
                self.current_vy = 0.0
                self.current_vz = 0.0
                self.current_yaw_rate = -VELOCITY_YAW_RATE_RAD_S
                self.current_type_mask = MASK_VELOCITY_WITH_YAW_RATE
                self.is_deadman_braked = False
                self.last_nudge_time = t_now

            elif action_id == ActionCode.CMD_YAW_RIGHT:
                self.current_vx = 0.0
                self.current_vy = 0.0
                self.current_vz = 0.0
                self.current_yaw_rate = VELOCITY_YAW_RATE_RAD_S
                self.current_type_mask = MASK_VELOCITY_WITH_YAW_RATE
                self.is_deadman_braked = False
                self.last_nudge_time = t_now

            elif action_id == ActionCode.CMD_STOP_HOVER:
                # Emergency Stop: immediately zero velocity and latch position hold
                self.current_vx = 0.0
                self.current_vy = 0.0
                self.current_vz = 0.0
                self.current_yaw_rate = 0.0
                self.current_type_mask = MASK_POSITION_HOLD
                self.is_deadman_braked = True
                self.last_nudge_time = 0.0

            elif action_id == ActionCode.CMD_SKIP_PHASE:
                # Mission phase advancement IPC flag
                try:
                    with open("/tmp/aerothon_skip_phase.flag", "w") as f:
                        f.write(str(t_now))
                except Exception as exc:
                    log.debug("Failed writing skip_phase flag: %s", exc)

            elif action_id == ActionCode.CMD_PAYLOAD_DROP:
                # Payload actuation IPC flag
                try:
                    with open("/tmp/aerothon_payload_drop.flag", "w") as f:
                        f.write(str(t_now))
                except Exception as exc:
                    log.debug("Failed writing payload_drop flag: %s", exc)

            elif action_id == ActionCode.CMD_QR_LOCK:
                # Visual QR lock marker mode
                pass

            elif action_id == ActionCode.CMD_ARM_DISARM:
                # Arm / disarm toggle
                pass

            elif action_id == ActionCode.CMD_LAND:
                # Precision landing mode
                pass

            self.executed_commands_count += 1

            # 4. Emit Executed log in Test Mode
            self.logger.log_exec(action_id, action_name)

    def emergency_stop(self) -> None:
        """Trigger immediate emergency stop and active zero-velocity hover brake."""
        self.process_command(ActionCode.CMD_STOP_HOVER)

    def trigger_deadman_brake(self) -> None:
        """Explicitly engage deadman auto-hover braking."""
        with self._lock:
            self.current_vx = 0.0
            self.current_vy = 0.0
            self.current_vz = 0.0
            self.current_yaw_rate = 0.0
            self.current_type_mask = MASK_POSITION_HOLD
            self.is_deadman_braked = True
            self.logger.log_deadman()

    def set_stealth(self, enabled: bool) -> bool:
        """Set stealth mode state."""
        return self.logger.set_stealth(enabled)

    def toggle_stealth(self) -> bool:
        """Toggle stealth mode state and return the new state."""
        return self.logger.toggle_stealth()

    def _stream_loop(self) -> None:
        """Continuous 20 Hz loop: evaluates deadman timer, streams setpoints, and heartbeats."""
        last_hb = 0.0

        while self.running:
            loop_start = time.monotonic()

            with self._lock:
                # Deadman Watchdog Check (0.8s inactivity timeout)
                if not self.is_deadman_braked and (loop_start - self.last_nudge_time >= self.deadman_timeout_s):
                    self.current_vx = 0.0
                    self.current_vy = 0.0
                    self.current_vz = 0.0
                    self.current_yaw_rate = 0.0
                    self.current_type_mask = MASK_POSITION_HOLD
                    self.is_deadman_braked = True
                    self.logger.log_deadman()

                vx = self.current_vx
                vy = self.current_vy
                vz = self.current_vz
                yaw_rate = self.current_yaw_rate
                type_mask = self.current_type_mask
                x = self.hold_x
                y = self.hold_y
                z = self.hold_z

            # Stream SET_POSITION_TARGET_LOCAL_NED at 20 Hz
            self._send_setpoint(loop_start, x, y, z, vx, vy, vz, yaw_rate, type_mask)

            # Emit 1 Hz Companion Heartbeat
            if self.emit_heartbeat and (loop_start - last_hb >= 1.0):
                last_hb = loop_start
                self._send_companion_heartbeat()

            # Maintain strict cadence
            elapsed = time.monotonic() - loop_start
            sleep_duration = self.stream_interval_s - elapsed
            if sleep_duration > 0.0:
                time.sleep(sleep_duration)

    def _send_setpoint(
        self,
        t_now: float,
        x: float,
        y: float,
        z: float,
        vx: float,
        vy: float,
        vz: float,
        yaw_rate: float,
        type_mask: int,
    ) -> None:
        """Encode and transmit SET_POSITION_TARGET_LOCAL_NED message."""
        time_boot_ms = int(t_now * 1000) & 0xFFFFFFFF

        sp = self.mav.set_position_target_local_ned_encode(
            time_boot_ms=time_boot_ms,
            target_system=self.target_system,
            target_component=self.target_component,
            coordinate_frame=MAV_FRAME_BODY_NED,
            type_mask=type_mask,
            x=x,
            y=y,
            z=z,
            vx=vx,
            vy=vy,
            vz=vz,
            afx=0.0,
            afy=0.0,
            afz=0.0,
            yaw=0.0,
            yaw_rate=yaw_rate,
        )

        # 1. Send via direct UDP socket if configured
        if self.sock and self.px4_target:
            try:
                payload = sp.pack(self.mav)
                self.sock.sendto(payload, self.px4_target)
                self.sent_setpoints_count += 1
            except Exception as exc:
                log.debug("UDP setpoint send error: %s", exc)

        # 2. Send via pymavlink connection if configured
        if self.mav_connection:
            try:
                self.mav_connection.mav.send(sp)
                self.sent_setpoints_count += 1
            except Exception as exc:
                log.debug("mav_connection setpoint send error: %s", exc)

    def _send_companion_heartbeat(self) -> None:
        """Transmit 1 Hz companion heartbeat (sysid=1, compid=191)."""
        hb = self.mav.heartbeat_encode(
            type=MAV_TYPE_ONBOARD_CONTROLLER,
            autopilot=MAV_AUTOPILOT_INVALID,
            base_mode=0,
            custom_mode=0,
            system_status=MAV_STATE_ACTIVE,
        )
        payload = hb.pack(self.mav)

        if self.sock and self.px4_target:
            try:
                self.sock.sendto(payload, self.px4_target)
                self.sent_heartbeats_count += 1
            except Exception as exc:
                log.debug("UDP heartbeat send error: %s", exc)

        if self.mav_connection:
            try:
                self.mav_connection.mav.send(hb)
                self.sent_heartbeats_count += 1
            except Exception as exc:
                log.debug("mav_connection heartbeat send error: %s", exc)

    def _emit_statustext(self, text: str, severity: int = MAV_SEVERITY_INFO) -> bool:
        """Send STATUSTEXT strictly as MAV_SEVERITY_INFO (6) clamped to <= 50 bytes."""
        return self.logger.emit(text, severity)
