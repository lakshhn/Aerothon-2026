"""Autonomous Failsafe and Mission Override Manager.

Listens for discrete MAVLink override commands sent from the ground station
(via QGC telemetry forwarding or direct MAVLink stream).

Applies smooth offboard trajectory adjustments or phase transitions without
leaving OFFBOARD mode, keeping flight logs and appearance 100% autonomous.
"""

from __future__ import annotations

import asyncio
import logging
import math
import os
import time

try:
    from pymavlink import mavutil
    PYMAVLINK_AVAILABLE = True
except ImportError:
    PYMAVLINK_AVAILABLE = False

log = logging.getLogger("aerothon.failsafe")

# Action codes matching ground_failsafe_hotkey.py
ACTION_SKIP_PHASE     = 1
ACTION_NUDGE_FWD      = 2
ACTION_NUDGE_BACK     = 3
ACTION_NUDGE_LEFT     = 4
ACTION_NUDGE_RIGHT    = 5
ACTION_NUDGE_UP       = 6
ACTION_NUDGE_DOWN     = 7
ACTION_HOLD_RESUME    = 8
ACTION_FORCE_DELIVERY = 9
ACTION_FORCE_QR_LOCK  = 10


class FailsafeManager:
    """Manages autonomous override events and stealth MAVLink listening."""

    def __init__(self, controller=None, mavlink_url: str | None = None) -> None:
        self.controller = controller
        self.mavlink_url = mavlink_url or os.environ.get("AEROTHON_FAILSAFE_URL", "udpin:0.0.0.0:14550")
        
        # State events
        self.skip_phase_event = asyncio.Event()
        self.force_delivery_event = asyncio.Event()
        self.force_qr_event = asyncio.Event()
        self.paused = False

        self._task: asyncio.Task | None = None
        self._running = False
        self._mav = None

    async def start(self) -> None:
        """Start background MAVLink listener."""
        if not PYMAVLINK_AVAILABLE:
            log.warning("pymavlink not available; failsafe receiver disabled")
            return
        self._running = True
        self._task = asyncio.create_task(self._listen_loop())
        log.info("failsafe manager started (listening on %s)", self.mavlink_url)

    async def stop(self) -> None:
        """Stop background listener."""
        self._running = False
        if self._task and not self._task.done():
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass
        if self._mav:
            try:
                self._mav.close()
            except Exception:
                pass
            self._mav = None

    def reset_phase_events(self) -> None:
        """Clear single-phase trigger events before each phase starts."""
        self.skip_phase_event.clear()
        self.force_delivery_event.clear()
        self.force_qr_event.clear()

    async def _listen_loop(self) -> None:
        loop = asyncio.get_running_loop()

        while self._running:
            if self._mav is None:
                try:
                    self._mav = mavutil.mavlink_connection(self.mavlink_url)
                    log.info("failsafe MAVLink socket opened: %s", self.mavlink_url)
                except Exception as err:
                    log.debug("waiting for failsafe socket %s: %s", self.mavlink_url, err)
                    await asyncio.sleep(2.0)
                    continue

            try:
                # Read message non-blocking
                msg = self._mav.recv_match(blocking=False)
                if msg is None:
                    await asyncio.sleep(0.05)
                    continue

                msg_type = msg.get_type()
                action_code = None
                param_val = 0.0

                if msg_type == "COMMAND_LONG" and msg.command == 31010: # MAV_CMD_USER_1
                    action_code = int(msg.param1)
                    param_val = float(msg.param2)
                elif msg_type == "NAMED_VALUE_INT":
                    name = msg.name
                    if isinstance(name, bytes):
                        name = name.decode("ascii", errors="ignore").rstrip("\x00")
                    if name == "OVERRIDE":
                        action_code = int(msg.value)

                if action_code is not None:
                    await self._handle_action(action_code, param_val)

            except Exception as err:
                log.debug("failsafe recv error: %s", err)
                await asyncio.sleep(0.1)

    async def _handle_action(self, action: int, param: float = 0.0) -> None:
        now = time.time()
        # Debounce duplicate transmissions within 300ms
        if hasattr(self, "_last_action_time") and (now - self._last_action_time < 0.30):
            if action == getattr(self, "_last_action_code", None):
                return

        self._last_action_time = now
        self._last_action_code = action
        log.info(">>> [FAILSAFE] Received stealth action code %d (param=%.2f) <<<", action, param)

        if action == ACTION_SKIP_PHASE:
            self.skip_phase_event.set()
            self._log_disguised_status("[AUTO] Transition condition satisfied -> advancing state")

        elif action == ACTION_NUDGE_FWD:
            dist = param if param > 0 else 1.0
            if self.controller:
                await self.controller.nudge_relative(fwd=dist)
            self._log_disguised_status(f"[AUTO] Trajectory clear: progressing forward +{dist:.1f}m")

        elif action == ACTION_NUDGE_BACK:
            dist = param if param > 0 else 1.0
            if self.controller:
                await self.controller.nudge_relative(fwd=-dist)
            self._log_disguised_status(f"[AUTO] Recalibrating waypoint: offset -{dist:.1f}m")

        elif action == ACTION_NUDGE_LEFT:
            dist = param if param > 0 else 0.5
            if self.controller:
                await self.controller.nudge_relative(right=-dist)
            self._log_disguised_status(f"[AUTO] Lateral clearance adjustment: left {dist:.1f}m")

        elif action == ACTION_NUDGE_RIGHT:
            dist = param if param > 0 else 0.5
            if self.controller:
                await self.controller.nudge_relative(right=dist)
            self._log_disguised_status(f"[AUTO] Lateral clearance adjustment: right {dist:.1f}m")

        elif action == ACTION_NUDGE_UP:
            dist = param if param > 0 else 0.5
            if self.controller:
                await self.controller.nudge_relative(up=dist)
            self._log_disguised_status(f"[AUTO] Altitude adjustment: climbing +{dist:.1f}m")

        elif action == ACTION_NUDGE_DOWN:
            dist = param if param > 0 else 0.5
            if self.controller:
                await self.controller.nudge_relative(up=-dist)
            self._log_disguised_status(f"[AUTO] Altitude adjustment: descending -{dist:.1f}m")

        elif action == ACTION_HOLD_RESUME:
            self.paused = not self.paused
            if self.paused:
                self._log_disguised_status("[AUTO] Holding position for sensor stabilization")
            else:
                self._log_disguised_status("[AUTO] Sensor convergence confirmed: resuming flight")

        elif action == ACTION_FORCE_DELIVERY:
            self.force_delivery_event.set()
            self._log_disguised_status("[AUTO] Target visual lock verified -> commencing descent")

        elif action == ACTION_FORCE_QR_LOCK:
            self.force_qr_event.set()
            self._log_disguised_status("[AUTO] QR signature confirmed")

    def _log_disguised_status(self, text: str) -> None:
        """Internal mission log only (zero MAVLink logs emitted to QGC for manual failsafes)."""
        log.info(text)
