"""Navigation: lawn-mower survey, corridor traversal, and the exit-banner scout.

All three are **coordinate-free** beyond the delivery-zone corners:

* **Survey** — a plain boustrophedon over the delivery corners. The red zone is NOT
  known up front, so coverage is full; ``seg_hits_rect`` + ``route_around_rect`` are
  kept so a phase can reroute a leg around a red rectangle it *detected* in flight
  (``detected_red_rect`` turns the blackboard keep-out circles into that rectangle).
* **Corridor** — fly the *detected* centerline (the banner's world-X) north until the
  known delivery boundary ``DELIVERY_Y_MIN``, using the forward range ray as a guard.
* **Scout** — sweep the delivery area at a fixed heading (no yaw) with the camera
  looking down; the exit banner is a flat ground marker, so a nadir view sees it from
  any heading. On detection, visual-center over it and land.
"""

from __future__ import annotations

import asyncio
import logging
import math

from .. import config
from . import perception
from .camera import Blackboard
from .flight import FlightController

log = logging.getLogger("aerothon.nav")

Waypoint = tuple[float, float]
Rect = tuple[float, float, float, float]   # (x0, y0, x1, y1)


# ========================================================================= #
# Delivery-area containment (no commanded waypoint ever leaves the walls)    #
# ========================================================================= #
def clamp_to_delivery(x: float, y: float,
                      margin: float = config.DELIVERY_SAFE_MARGIN) -> Waypoint:
    """Clamp a waypoint to the delivery interior — a hard guarantee the drone never gets
    commanded into/through a wall, whatever the planner/reroute/projection produced."""
    return (min(max(x, config.DELIVERY_X_MIN + margin), config.DELIVERY_X_MAX - margin),
            min(max(y, config.DELIVERY_Y_MIN + margin), config.DELIVERY_Y_MAX - margin))


def _in_delivery(x: float, y: float) -> bool:
    return (config.DELIVERY_X_MIN <= x <= config.DELIVERY_X_MAX
            and config.DELIVERY_Y_MIN <= y <= config.DELIVERY_Y_MAX)


# ========================================================================= #
# Visual-servo centering (shared by QR delivery + entrance/exit banners)     #
# ========================================================================= #
async def visual_center(controller: FlightController, bb: Blackboard, alt: float,
                        detect_fn, offset_of, centroid_of, record=None,
                        clamp: bool = True,
                        speed: float = config.SPEED_APPROACH,
                        tol: float = config.CENTER_TOL_NORM,
                        max_misses: int = config.CENTER_MAX_MISSES,
                        max_iters: int = config.CENTER_MAX_ITERS,
                        yaw_deg: float | None = None,
                        clamp_bounds: tuple[float, float, float, float] | None = None) -> Waypoint | None:
    """Servo a detected feature under the nadir camera and return the world point centered.

    Generic over the detector so QR delivery and the green banners share one robust loop:

    * ``detect_fn(frame)``  -> a detection object, or None if not seen this frame (run on a
      worker thread, so a slow decode never blocks the setpoint loop).
    * ``offset_of(det)``    -> ``(ox, oy)`` normalised (-1..1) image offset.
    * ``centroid_of(det)``  -> ``(u, v)`` pixel centroid (back-projected to world).
    * ``record(det)``       -> optional side effect (e.g. update the blackboard last-seen).

    Crucially it **tolerates up to ``max_misses`` consecutive missed detections** instead
    of bailing on the first — that was why centering "logged but never moved". It keeps
    nudging toward the projected target until the offset is within ``tol`` or the
    iteration budget is spent. With ``clamp`` (default) every commanded point is kept
    inside the delivery interior; pass ``clamp=False`` when centering *outside* the
    delivery zone (the corridor-entrance banner sits south of it). Pass ``clamp_bounds``
    for custom safety boxes (e.g. exit corridor entrance).
    Returns the final world target, or None if the feature was never seen.
    """
    period = 1.0 / config.PERCEPTION_HZ
    misses = 0
    last_world: Waypoint | None = None
    target_yaw = config.SURVEY_HEADING_DEG if yaw_deg is None else yaw_deg
    for _ in range(max_iters):
        frame, _ = bb.get_frame()
        if frame is None:
            await asyncio.sleep(period)
            continue
        det = await asyncio.to_thread(detect_fn, frame)
        if det is None:
            misses += 1
            if misses > max_misses:
                break
            await asyncio.sleep(period)
            continue
        misses = 0
        if record is not None:
            record(det)
        ox, oy = offset_of(det)
        cu, cv = centroid_of(det)
        pose = controller.world_pose()
        wx, wy = perception.project_nadir_to_world(cu, cv, pose)
        if clamp_bounds is not None:
            bx0, bx1, by0, by1 = clamp_bounds
            last_world = (min(max(wx, bx0), bx1), min(max(wy, by0), by1))
        elif clamp:
            last_world = clamp_to_delivery(wx, wy)
        else:
            last_world = (wx, wy)
        dist = math.hypot(last_world[0] - pose[0], last_world[1] - pose[1])
        if abs(ox) < tol and abs(oy) < tol:
            log.info("Visual centering converged within buffer (ox=%.2f, oy=%.2f, dist=%.2fm)", ox, oy, dist)
            break
        # Smooth continuous motion towards target with gentle approach speed (no start-stop jerk)
        await controller.aim(last_world[0], last_world[1], alt, yaw_deg=target_yaw, speed=speed)
        await asyncio.sleep(min(0.8, max(0.3, dist / max(0.5, speed))))
    return last_world


# ========================================================================= #
# Lawn-mower survey (plain boustrophedon over the delivery corners)         #
# ========================================================================= #
def survey_bounds() -> tuple[float, float, float, float]:
    b = config.SURVEY_BOUNDS
    return b.x_min, b.x_max, b.y_min, b.y_max


def line_spacing(altitude: float = config.ALT_SURVEY,
                 sidelap: float = config.SURVEY_SIDELAP) -> float:
    """Distance between adjacent strips (m) — perpendicular footprint × (1-sidelap)."""
    fx, fy = config.ground_footprint(altitude)
    swath = fy if config.SURVEY_ALONG_X else fx
    return max(0.5, swath * (1.0 - sidelap))


def num_lines(altitude: float = config.ALT_SURVEY,
              sidelap: float = config.SURVEY_SIDELAP) -> int:
    x_min, x_max, y_min, y_max = survey_bounds()
    span = (y_max - y_min) if config.SURVEY_ALONG_X else (x_max - x_min)
    return max(2, int(math.ceil(span / line_spacing(altitude, sidelap))) + 1)


def plan(altitude: float = config.ALT_SURVEY,
         sidelap: float = config.SURVEY_SIDELAP) -> list[Waypoint]:
    """Ordered survey waypoints: full-width strips snaking across the delivery area.

    No red avoidance is baked in (we don't know where red is) — a phase reroutes legs
    live as it discovers red. One fixed heading is flown, so the legs make smooth,
    real-drone-safe motion.
    """
    x_min, x_max, y_min, y_max = survey_bounds()
    n = num_lines(altitude, sidelap)
    ys = [y_min + i * (y_max - y_min) / (n - 1) for i in range(n)]
    out: list[Waypoint] = []
    for i, y in enumerate(ys):
        a, b = (x_min, x_max) if i % 2 == 0 else (x_max, x_min)
        out.append((a, y))
        out.append((b, y))
    return out


# ---- segment vs rectangle (Liang-Barsky) + corner reroute ---------------- #
def seg_hits_rect(p: Waypoint, q: Waypoint, rect: Rect) -> bool:
    """True if the straight segment p->q touches the axis-aligned rectangle."""
    x0, y0, x1, y1 = rect
    dx, dy = q[0] - p[0], q[1] - p[1]
    t0, t1 = 0.0, 1.0
    for pe, qe in ((-dx, p[0] - x0), (dx, x1 - p[0]),
                   (-dy, p[1] - y0), (dy, y1 - p[1])):
        if pe == 0:
            if qe < 0:
                return False
        else:
            t = qe / pe
            if pe < 0:
                if t > t1:
                    return False
                t0 = max(t0, t)
            else:
                if t < t0:
                    return False
                t1 = min(t1, t)
    return t0 <= t1


def route_around_rect(p: Waypoint, q: Waypoint, rect: Rect,
                      eps: float = 1e-3) -> list[Waypoint]:
    """Intermediate waypoints so p->...->q goes around ``rect`` (empty if it doesn't).

    The hit-test uses the rect deflated by ``eps`` so legs that merely run along or
    end on the boundary don't trigger a spurious detour — only legs through the
    interior do. The two corner waypoints sit on the (already clearance-expanded) rect.
    """
    x0, y0, x1, y1 = rect
    if not seg_hits_rect(p, q, (x0 + eps, y0 + eps, x1 - eps, y1 - eps)):
        return []
    mid_y = 0.5 * (p[1] + q[1])
    y_edge = y0 if abs(mid_y - y0) <= abs(mid_y - y1) else y1
    left, right = (x0, y_edge), (x1, y_edge)
    return [left, right] if p[0] <= q[0] else [right, left]


def detected_red_rect(keepouts: list[tuple[float, float, float]],
                      clearance: float = config.RED_CLEARANCE_M) -> Rect | None:
    """Bounding rectangle (+ clearance) of the discovered red keep-out circles.

    Only keep-outs whose *centre* is inside the delivery area are bounded — that drops
    spurious far hits (a stray red-brown corridor obstacle / wall edge seen in passing)
    that would otherwise inflate the rect and push a detour corner past a wall. The result
    is then clamped to the survey bounds so a detour corner can never sit on/over a wall.
    """
    inside = [(kx, ky, kr) for kx, ky, kr in keepouts if _in_delivery(kx, ky)]
    if not inside:
        return None
    bx0, bx1, by0, by1 = survey_bounds()
    x0 = max(bx0, min(kx - kr for kx, _, kr in inside) - clearance)
    y0 = max(by0, min(ky - kr for _, ky, kr in inside) - clearance)
    x1 = min(bx1, max(kx + kr for kx, _, kr in inside) + clearance)
    y1 = min(by1, max(ky + kr for _, ky, kr in inside) + clearance)
    if x0 >= x1 or y0 >= y1:
        return None
    return (x0, y0, x1, y1)


# ========================================================================= #
# Forward corridor traversal (detected centerline, known exit boundary)     #
# ========================================================================= #
_STOP_DISTANCE_M = 1.5


async def corridor_traverse(controller: FlightController, bb: Blackboard,
                            center_x: float, heading_deg: float = 0.0) -> bool:
    """Hold the *detected* centerline X and fly north until the delivery boundary.

    ``center_x`` comes from visually centering over the entrance banner — nothing
    about the corridor is hardcoded. Stops at the known ``DELIVERY_Y_MIN`` corner. The
    single forward range ray is a guard only (it can't sense the side walls; centerline
    hold keeps us off them).

    The whole corridor is flown as ONE continuous motion: aim at the exit once and poll,
    so there's no per-metre decelerate-to-zero stutter. The drone only pauses if the
    forward range guard trips, then resumes once the way is clear.
    """
    alt = min(config.ALT_CORRIDOR, config.ALT_CORRIDOR_CEILING - 0.2)
    goal_y = config.DELIVERY_Y_MIN
    log.info("entering corridor at centerline X=%.2f, alt=%.1f m", center_x, alt)
    period = 1.0 / config.SETPOINT_RATE_HZ
    await controller.aim(center_x, goal_y, alt, heading_deg, config.SPEED_CORRIDOR)
    while not controller.arrived(center_x, goal_y, alt):
        if bb.get_range() < _STOP_DISTANCE_M:
            _, y, _, _ = controller.world_pose()
            log.warning("obstacle %.2f m ahead — holding", bb.get_range())
            await controller.hold(center_x, y, alt, heading_deg, seconds=0.5)
            # Re-issue the continuous setpoint once the path clears so motion stays smooth.
            if bb.get_range() >= _STOP_DISTANCE_M:
                await controller.aim(center_x, goal_y, alt, heading_deg, config.SPEED_CORRIDOR)
            continue
        await asyncio.sleep(period)
    log.info("corridor cleared at Y=%.1f", goal_y)
    return True


# ========================================================================= #
# Exit-banner scout: smooth sweep (no yaw), nadir-detect, center + land      #
# ========================================================================= #
_SCOUT_INSET = config.SURVEY_MARGIN + 1.0
_SCOUT_BANNER_MIN_FRAC = 0.004   # flat ground banner is small from 6 m; modest gate


def _sweep_lines(alt: float) -> list[tuple[Waypoint, Waypoint]]:
    """East-west sweep legs covering the delivery area, south edge first (the banner
    lives at the south edge), snaking so consecutive legs share an endpoint."""
    x0 = config.DELIVERY_X_MIN + _SCOUT_INSET
    x1 = config.DELIVERY_X_MAX - _SCOUT_INSET
    y0 = config.DELIVERY_Y_MIN + _SCOUT_INSET
    y1 = config.DELIVERY_Y_MAX - _SCOUT_INSET
    spacing = max(2.0, line_spacing(alt))
    n = max(1, int(math.ceil((y1 - y0) / spacing)))
    legs: list[tuple[Waypoint, Waypoint]] = []
    for i in range(n + 1):
        y = y0 + i * (y1 - y0) / n
        a, b = (x0, x1) if i % 2 == 0 else (x1, x0)
        legs.append(((a, y), (b, y)))
    return legs


async def scout(controller: FlightController, bb: Blackboard,
                gimbal: "perception.Gimbal") -> bool:
    """Sweep the delivery area looking down (no airframe yaw) until the green banner is
    seen, then center over it and land. Stays OUT of the red zone two ways: every leg is
    rerouted around the mapped red rect (from the survey) and a live nadir-red backstop
    bails a leg if red ever appears below. Returns True if it landed on the banner."""
    alt = config.ALT_PERIMETER
    gimbal.look_down()
    red = bb.get_red_rect()
    log.info("scouting for exit banner (nadir sweep, fixed heading)%s",
             "" if red is None else " — avoiding mapped red %s" % (tuple(round(v, 1) for v in red),))

    for (xa, y), (xb, _) in _sweep_lines(alt):
        # Build this leg's waypoints, detouring around the mapped red rect, all clamped.
        pts = [clamp_to_delivery(*p) for p in
               [(xa, y)] + (route_around_rect((xa, y), (xb, y), red) if red else []) + [(xb, y)]]
        det = await _fly_leg_watching(controller, bb, pts, alt)
        if det is not None:
            log.info("EXIT BANNER seen (area=%.2f%%) — centering + landing",
                     det.area_frac * 100)
            await _center_and_land(controller, bb)
            return True
    log.warning("exit banner not found on the sweep")
    return False


async def _fly_leg_watching(controller: FlightController, bb: Blackboard,
                            pts: list[Waypoint], alt: float):
    """Fly through the (already red-detoured, clamped) leg waypoints in continuous motion,
    watching for the green banner. Returns the detection the moment it's confirmed; bails
    the leg (returns None) if red shows up under the nadir camera."""
    period = 1.0 / config.PERCEPTION_HZ
    for x, y in pts:
        await controller.aim(x, y, alt, config.SURVEY_HEADING_DEG, config.SPEED_SURVEY)
        while not controller.arrived(x, y, alt):
            frame, _ = bb.get_frame()
            if frame is not None:
                if await asyncio.to_thread(perception.red_nadir_frac, frame) \
                        > config.RED_NADIR_FRAC_TRIGGER:
                    log.warning("red under nadir during scout — bailing this leg")
                    return None
                det = await asyncio.to_thread(perception.detect, frame)
                if det.found and det.area_frac >= _SCOUT_BANNER_MIN_FRAC:
                    return det
            await asyncio.sleep(period)
    return None


def _detect_banner(frame):
    """Banner detector for the shared servo: a confirmed green banner or None."""
    det = perception.detect(frame)
    return det if det.found and det.area_frac >= _SCOUT_BANNER_MIN_FRAC else None


async def _center_and_land(controller: FlightController, bb: Blackboard) -> None:
    """Visual-servo the green banner under the nadir camera (miss-tolerant), then land."""
    await visual_center(controller, bb, config.ALT_PERIMETER,
                        detect_fn=_detect_banner,
                        offset_of=lambda d: (d.offset_x, d.offset_y),
                        centroid_of=lambda d: d.centroid)
    await controller.land()
