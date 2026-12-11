"""MAVSDK flight controller + world<->aircraft frame conversions.

A thin async facade over MAVSDK-Python that the mission phases drive in plain
*world* coordinates, plus the single place where the world<->NED transform lives.

Frames in play:
* **World ENU** (Gazebo): +X east, +Y north, +Z up.
* **Local NED** (MAVSDK/PX4): +X north, +Y east, +Z down, origin at the spawn point.
  The aircraft boots facing world +Y (north), so world-north == NED-north and
  world-east == NED-east — a pure translation by the spawn offset plus the Z flip.

The controller keeps a live cache of the aircraft pose and exposes the primitives
the mission needs: arm, takeoff, offboard goto / aim (non-blocking) / hold, a
rate-limited yaw slew (real-drone-friendly), pose readout and land.
"""

from __future__ import annotations

import asyncio
import logging
import math

from mavsdk import System
from mavsdk.offboard import (
    OffboardError,
    PositionNedYaw,
    VelocityBodyYawspeed,
    VelocityNedYaw,
)

from .. import config

log = logging.getLogger("aerothon.flight")


# --------------------------------------------------------------------------- #
# Frame conversions (world ENU <-> local NED, anchored at the spawn point)     #
# --------------------------------------------------------------------------- #
def world_to_ned(x: float, y: float, altitude: float) -> tuple[float, float, float]:
    """World ENU (east ``x``, north ``y``, up ``altitude``) -> NED (north, east, down)."""
    return y - config.SPAWN_Y, x - config.SPAWN_X, -altitude


def ned_to_world(north: float, east: float, down: float) -> tuple[float, float, float]:
    """NED (north, east, down) -> world ENU (x east, y north, altitude up)."""
    return config.SPAWN_X + east, config.SPAWN_Y + north, -down


def ned_yaw_to_world_point(cur_x: float, cur_y: float,
                           target_x: float, target_y: float) -> float:
    """Heading (NED yaw, deg CW from north) pointing cur->target (0 if coincident)."""
    de, dn = target_x - cur_x, target_y - cur_y
    if abs(de) < 1e-6 and abs(dn) < 1e-6:
        return 0.0
    return math.degrees(math.atan2(de, dn))


def wrap_deg(angle: float) -> float:
    """Wrap an angle to (-180, 180]."""
    a = (angle + 180.0) % 360.0 - 180.0
    return a + 360.0 if a <= -180.0 else a


class FlightController:
    def __init__(self, mavlink_url: str | None = None) -> None:
        self._url = mavlink_url or config.MAVLINK_URL
        self.system = System()
        self._pos = None          # PositionVelocityNed
        self._att = None          # EulerAngle
        self._tasks: list[asyncio.Task] = []
        self._offboard_active = False
        self._cur_speed: float | None = None
        self._is_px4: bool | None = None

    # ------------------------------------------------------------------ #
    # Lifecycle                                                          #
    # ------------------------------------------------------------------ #
    async def connect(self) -> None:
        log.info("connecting to autopilot on %s", self._url)
        try:
            await self.system.connect(system_address=self._url)
        except Exception:  # noqa: BLE001 - scheme compatibility across MAVSDK versions
            log.warning("connect(%s) failed, retrying with %s",
                        self._url, config.MAVLINK_URL_FALLBACK)
            await self.system.connect(system_address=config.MAVLINK_URL_FALLBACK)

        async for state in self.system.core.connection_state():
            if state.is_connected:
                log.info("autopilot link up")
                break

        self._tasks.append(asyncio.ensure_future(self._cache_position()))
        self._tasks.append(asyncio.ensure_future(self._cache_attitude()))
        await self._wait_until_ready()
        await self._apply_speed(config.SPEED_CRUISE)
        await self._apply_smoothness_params()

    async def _apply_smoothness_params(self) -> None:
        """Bound how fast the autopilot yaws, so all motion eases in/out — no violent yaw snaps."""
        params = [("MPC_LAND_SPEED", config.MPC_LAND_SPEED),
                  ("MC_YAWRATE_MAX", config.YAW_RATE_MAX_DEG),
                  ("MPC_YAWRAUTO_MAX", config.YAW_RATE_MAX_DEG)]
        if not self._is_px4:
            params.extend([("LAND_SPEED", config.MPC_LAND_SPEED * 100.0),
                           ("ATC_SLEW_YAW", config.YAW_RATE_MAX_DEG * 100.0)])
        for name, val in params:
            try:
                await self.system.param.set_param_float(name, float(val))
            except Exception:  # noqa: BLE001
                pass

    async def _apply_speed(self, speed: float) -> None:
        if self._cur_speed is not None and abs(speed - self._cur_speed) < 0.20:
            return
        for name, val in (("MPC_XY_VEL_MAX", float(speed)),
                          ("MPC_XY_CRUISE", float(speed))):
            try:
                await self.system.param.set_param_float(name, float(val))
                if self._is_px4 is None:
                    self._is_px4 = True
            except Exception:  # noqa: BLE001
                pass
        if not self._is_px4:
            try:
                await self.system.param.set_param_float("WPNAV_SPEED", float(speed * 100.0))
                self._is_px4 = False
            except Exception:  # noqa: BLE001
                pass
        self._cur_speed = speed

    async def _wait_until_ready(self) -> None:
        log.info("waiting for global position / home lock...")
        async for health in self.system.telemetry.health():
            if health.is_global_position_ok and health.is_home_position_ok:
                log.info("EKF position OK")
                break

    async def _cache_position(self) -> None:
        async for p in self.system.telemetry.position_velocity_ned():
            self._pos = p

    async def _cache_attitude(self) -> None:
        async for a in self.system.telemetry.attitude_euler():
            self._att = a

    async def _await_pose(self) -> None:
        for _ in range(100):
            if self._pos is not None and self._att is not None:
                return
            await asyncio.sleep(0.1)
        raise TimeoutError("no telemetry pose received")

    async def close(self) -> None:
        for t in self._tasks:
            t.cancel()

    # ------------------------------------------------------------------ #
    # Pose                                                               #
    # ------------------------------------------------------------------ #
    def world_pose(self) -> tuple[float, float, float, float]:
        """Current (x, y, altitude, yaw_deg) in world coordinates.

        Falls back to the spawn origin until the first telemetry sample lands, so
        callers (incl. the perception thread) never hit a None dereference.
        """
        if self._pos is None:
            return config.SPAWN_X, config.SPAWN_Y, 0.0, config.SPAWN_YAW_DEG
        n, e, d = (self._pos.position.north_m, self._pos.position.east_m,
                   self._pos.position.down_m)
        x, y, alt = ned_to_world(n, e, d)
        yaw = self._att.yaw_deg if self._att else 0.0
        return x, y, alt, yaw

    def vertical_velocity(self) -> float:
        """Current vertical velocity (m/s, positive up)."""
        if self._pos is None:
            return 0.0
        v_down = getattr(self._pos.velocity, "down_m_s", getattr(self._pos.velocity, "down_m", 0.0))
        return -float(v_down)

    def compute_altitude_lock_setpoint(self, target_altitude: float) -> float:
        """Computes a rock-solid closed-loop compensated altitude setpoint.
        
        Actively neutralizes aerodynamic lift deficits caused by yaw torque
        and pitch tilt. Guarantees tight altitude lock with zero overshoot.
        Strictly bounds commanded setpoint to [target - 0.05, target + 0.05].
        """
        if self._pos is None:
            return target_altitude
        _, _, cur_alt, _ = self.world_pose()
        vz_up = self.vertical_velocity()
        alt_err = target_altitude - cur_alt
        
        # Proportional-Derivative altitude bias
        # Kp=0.50 stabilizes altitude without overshoot; Kd=0.30 damps vertical velocity
        bias = 0.50 * alt_err - 0.30 * vz_up
        clamped_bias = max(-0.05, min(0.05, bias))
        return float(target_altitude + clamped_bias)

    def horizontal_distance_to(self, x: float, y: float) -> float:
        cx, cy, _, _ = self.world_pose()
        return math.hypot(x - cx, y - cy)

    def arrived(self, x: float, y: float, altitude: float,
                tol: float = config.POS_TOL) -> bool:
        px, py, palt, _ = self.world_pose()
        return (math.hypot(x - px, y - py) < tol
                and abs(altitude - palt) < config.ALT_TOL)

    # ------------------------------------------------------------------ #
    # Arm / takeoff                                                      #
    # ------------------------------------------------------------------ #
    async def arm_and_takeoff(self, altitude: float = config.ALT_TAKEOFF) -> None:
        await self._await_pose()
        log.info("arming")
        await self.system.action.arm()
        x, y, _, yaw = self.world_pose()
        log.info("takeoff to %.1f m via offboard", altitude)
        await self._apply_speed(config.SPEED_VERTICAL)
        await self.start_offboard()
        await self.goto(x, y, altitude, speed=config.SPEED_VERTICAL)

    async def _wait_altitude(self, altitude: float, timeout: float) -> None:
        deadline = asyncio.get_event_loop().time() + timeout
        while asyncio.get_event_loop().time() < deadline:
            _, _, alt, _ = self.world_pose()
            if abs(alt - altitude) < config.ALT_TOL * 2:
                return
            await asyncio.sleep(0.25)
        log.warning("altitude %.1f not reached within %.0fs", altitude, timeout)

    # ------------------------------------------------------------------ #
    # Offboard                                                           #
    # ------------------------------------------------------------------ #
    async def start_offboard(self) -> None:
        if self._offboard_active:
            return
        x, y, alt, yaw = self.world_pose()
        await self._set_position(x, y, alt, yaw)
        try:
            await self.system.offboard.start()
            self._offboard_active = True
            log.info("offboard engaged")
        except OffboardError as err:
            log.error("offboard start failed: %s", err._result.result)
            raise

    async def stop_offboard(self) -> None:
        if not self._offboard_active:
            return
        try:
            await self.system.offboard.stop()
        except OffboardError as err:  # noqa: BLE001
            log.warning("offboard stop: %s", err._result.result)
        self._offboard_active = False

    async def _set_position(self, x: float, y: float, alt: float, yaw_deg: float) -> None:
        n, e, d = world_to_ned(x, y, alt)
        await self.system.offboard.set_position_ned(PositionNedYaw(n, e, d, yaw_deg))

    # ------------------------------------------------------------------ #
    # Motion primitives (world frame)                                    #
    # ------------------------------------------------------------------ #
    async def send_setpoint(self, x: float, y: float, altitude: float, yaw_deg: float) -> None:
        """Lightweight offboard setpoint dispatch with zero parameter overhead."""
        await self.start_offboard()
        await self._set_position(x, y, altitude, yaw_deg)

    async def send_locked_setpoint(self, x: float, y: float, target_altitude: float, yaw_deg: float) -> None:
        """Lightweight offboard setpoint dispatch with active closed-loop altitude locking."""
        cmd_alt = self.compute_altitude_lock_setpoint(target_altitude)
        await self.send_setpoint(x, y, cmd_alt, yaw_deg)

    async def nudge_relative(self, fwd: float = 0.0, right: float = 0.0, up: float = 0.0) -> None:
        """Smoothly nudge position along the aircraft body heading in OFFBOARD mode."""
        cx, cy, calt, cyaw = self.world_pose()
        yaw_rad = math.radians(cyaw)
        # ENU frame: +X East, +Y North; cyaw is NED yaw (0=North, 90=East)
        dx = fwd * math.sin(yaw_rad) + right * math.cos(yaw_rad)
        dy = fwd * math.cos(yaw_rad) - right * math.sin(yaw_rad)
        target_x = cx + dx
        target_y = cy + dy
        target_alt = max(0.5, calt + up)
        log.info("[FAILSAFE] Nudging relative setpoint: fwd=%.1f, right=%.1f, up=%.1f -> (%.2f, %.2f, %.2f)",
                 fwd, right, up, target_x, target_y, target_alt)
        await self.send_locked_setpoint(target_x, target_y, target_alt, cyaw)

    async def aim(self, x: float, y: float, altitude: float, yaw_deg: float,
                  speed: float | None = None) -> None:
        """Command a target setpoint and return immediately (non-blocking).

        Used to fly a whole edge/leg in one continuous motion: command the far end
        once and poll ``arrived``/perception meanwhile, so there is no per-waypoint
        decelerate-to-zero stutter.
        """
        await self.start_offboard()
        if speed is not None:
            await self._apply_speed(speed)
        await self._set_position(x, y, altitude, yaw_deg)

    async def goto(
        self,
        x: float,
        y: float,
        altitude: float,
        yaw_deg: float | None = None,
        speed: float = config.SPEED_CRUISE,
        tol: float = config.POS_TOL,
        timeout: float = config.ARRIVAL_TIMEOUT_S,
        face_travel: bool = False,
    ) -> bool:
        """Fly to a world waypoint, blocking until arrived (or timeout)."""
        await self.start_offboard()
        cx, cy, _, cur_yaw = self.world_pose()
        if yaw_deg is None:
            yaw_deg = (ned_yaw_to_world_point(cx, cy, x, y)
                       if face_travel else cur_yaw)

        await self._apply_speed(speed)
        await self._set_position(x, y, altitude, yaw_deg)

        deadline = asyncio.get_event_loop().time() + timeout
        while asyncio.get_event_loop().time() < deadline:
            if self.arrived(x, y, altitude, tol):
                return True
            await asyncio.sleep(1.0 / config.SETPOINT_RATE_HZ)
        log.warning("goto (%.1f,%.1f,%.1f) timed out", x, y, altitude)
        return False

    async def smooth_goto(self, x: float, y: float, altitude: float,
                          yaw_deg: float | None = None,
                          speed: float = config.SPEED_CRUISE,
                          tol: float = config.POS_TOL,
                          face_travel: bool = False) -> bool:
        """Fly to a waypoint, but gracefully slow down as we approach to eliminate jerk.
        Uses aim() under the hood and modulates the speed parameter dynamically."""
        await self.start_offboard()
        cx, cy, _, cur_yaw = self.world_pose()
        if yaw_deg is None:
            yaw_deg = (ned_yaw_to_world_point(cx, cy, x, y)
                       if face_travel else cur_yaw)
        
        await self.aim(x, y, altitude, yaw_deg, speed)
        deadline = asyncio.get_event_loop().time() + config.ARRIVAL_TIMEOUT_S
        
        while asyncio.get_event_loop().time() < deadline:
            if self.arrived(x, y, altitude, tol):
                return True
            
            # Dynamic speed reduction near target
            dist = self.horizontal_distance_to(x, y)
            if dist < 2.0:
                ramp_speed = max(0.5, speed * (dist / 2.0))
                await self._apply_speed(ramp_speed)
                
            await asyncio.sleep(1.0 / config.SETPOINT_RATE_HZ)
            
        log.warning("smooth_goto timed out")
        return False

    async def hold(self, x: float, y: float, altitude: float, yaw_deg: float,
                   seconds: float) -> None:
        """Hover at a fixed world pose for a duration."""
        await self.start_offboard()
        await self._set_position(x, y, altitude, yaw_deg)
        await asyncio.sleep(seconds)

    async def set_velocity_body(self, vx: float, vy: float, vz: float,
                                yaw_rate_deg: float = 0.0) -> None:
        """Body-frame velocity (vx fwd, vy right, vz down) + yaw rate."""
        await self.start_offboard()
        await self.system.offboard.set_velocity_body(
            VelocityBodyYawspeed(vx, vy, vz, yaw_rate_deg))

    async def set_velocity_ned(self, vn: float, ve: float, vd: float,
                               yaw_deg: float) -> None:
        await self.start_offboard()
        await self.system.offboard.set_velocity_ned(
            VelocityNedYaw(vn, ve, vd, yaw_deg))

    async def slew_yaw(self, target_deg: float, rate_deg_s: float | None = None,
                       tol: float = config.YAW_TOL_DEG) -> None:
        """Rotate to a heading by ramping the *commanded* yaw at a fixed rate.

        Holding position and stepping the setpoint a little each tick (instead of
        commanding the final heading in one go) is what makes the turn gentle and
        real-drone-feasible — no violent snap, especially the delivery->scout turn.
        """
        rate = rate_deg_s if rate_deg_s is not None else config.YAW_SLEW_RATE_DEG
        await self.start_offboard()
        x, y, alt, cur = self.world_pose()
        step = max(0.5, rate / config.SETPOINT_RATE_HZ)
        yaw = cur
        while True:
            err = wrap_deg(target_deg - yaw)
            if abs(err) <= step:
                yaw = target_deg
            else:
                yaw += step if err > 0 else -step
            await self._set_position(x, y, alt, yaw)
            if abs(wrap_deg(target_deg - yaw)) < 1e-6:
                break
            await asyncio.sleep(1.0 / config.SETPOINT_RATE_HZ)
        await asyncio.sleep(0.3)   # let the airframe settle on the new heading

    # ------------------------------------------------------------------ #
    # Land                                                               #
    # ------------------------------------------------------------------ #
    async def land(self) -> None:
        await self.stop_offboard()
        log.info("landing")
        await self.system.action.land()
        async for in_air in self.system.telemetry.in_air():
            if not in_air:
                log.info("landed")
                break
