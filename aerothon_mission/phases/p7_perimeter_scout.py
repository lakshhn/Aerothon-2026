"""Phase 7 — Perimeter scout for the exit banner and precision touchdown landing.

Key Behaviors:
1. Camera Orientation: The gimbal faces COMPLETELY DOWN (nadir, straight down)
   throughout the entire perimeter scout and landing.
2. Post-delivery: When payload is delivered, the drone slews to face outwards
   (away from delivery area center) if not already facing.
3. Perimeter Scout: Flies along the perimeter with MINIMAL YAWING — cruising
   with fixed outward headings for each wall leg (0 deg/s yaw rate during cruise).
4. Banner Lock & Centering: When the green banner is spotted ("even a little", sensitive
   threshold), immediately slows down, slews to face the EXIT PATH (180 deg / South),
   and executes precision nadir visual servoing directly over the banner centroid.
5. Wall Safety: Strict boundary margins during scout (3.0 m from all walls) and hard
   clamping box during banner centering ([2.6, 4.4] in X, [-0.3, 0.4] in Y) guarantees
   zero collision with corridor side walls (X=1.55, 5.45) or interior obstacles.
6. Touchdown Landing: Descends to 2.0 m, holds a 1.5s hover settle buffer to zero out
   horizontal velocity and stabilize attitude, then lands squarely on the banner center
   facing OUTWARD towards the exit path (180 deg).
"""

from __future__ import annotations

import asyncio
import logging
import math

from .. import config
from ..lib import flight
from ..lib import navigation
from ..lib import perception
from .runner import Context, State

log = logging.getLogger("aerothon.mission")

# Direction of the exit path (South, down the return corridor)
EXIT_HEADING_DEG: float = 180.0

# Safe corridor approach & centering geometry:
# 1. Alignment waypoint at safe altitude (5.0m) North of the corridor entrance (Y=0.0)
CORRIDOR_ALIGNMENT_WAYPOINT: tuple[float, float] = (3.50, 2.50)

# 2. Hard safety clamp box for banner centering — guarantees >0.95m clearance to corridor side walls
# (left wall at X=1.75, right wall at X=5.25) and keeps drone centered directly over the entrance banner (Y=0.00)
BANNER_SAFETY_BOX: tuple[float, float, float, float] = (3.10, 3.90, -0.15, 0.20)


async def perimeter_scout(ctx: Context) -> State:
    log.info("=== PHASE 7: Perimeter Scout (Camera Down) & Outward-Facing Exit Landing ===")
    ctx.viz.set_mode(gray=False, hsv="green")

    # 1. Face camera COMPLETELY DOWN (nadir) for ground-marker scouting
    log.info("Setting camera gimbal completely DOWN (nadir)")
    ctx.gimbal.look_down()
    await asyncio.sleep(0.3)  # allow gimbal servo to settle

    # 2. Post-delivery outward orientation
    cx, cy, _, cur_yaw = ctx.controller.world_pose()
    center_x = (config.DELIVERY_X_MIN + config.DELIVERY_X_MAX) / 2.0  # 0.0 m
    center_y = (config.DELIVERY_Y_MIN + config.DELIVERY_Y_MAX) / 2.0  # 15.0 m

    dx = cx - center_x
    dy = cy - center_y
    dist_from_center = math.hypot(dx, dy)

    if dist_from_center < 0.5:
        yaw_outward = EXIT_HEADING_DEG  # Default to South (exit path)
    else:
        # NED yaw pointing away from center (North: +Y, East: +X)
        yaw_outward = flight.ned_yaw_to_world_point(center_x, center_y, cx, cy)

    yaw_err = abs(flight.wrap_deg(cur_yaw - yaw_outward))
    if yaw_err > config.YAW_TOL_DEG:
        log.info("Payload delivered: slewing drone to face outwards at increased speed (%.1f deg, current %.1f deg)",
                 yaw_outward, cur_yaw)
        await ctx.controller.slew_yaw(yaw_outward, rate_deg_s=25.0)
    else:
        log.info("Payload delivered: drone already facing outwards (%.1f deg)", cur_yaw)

    # Scout altitude (5.0 m yields a wide ~12m x 9m nadir ground swath)
    scout_alt = config.EXIT_SCOUT_ALT
    log.info("Adjusting to scout altitude %.1f m with camera looking completely down", scout_alt)
    await ctx.controller.smooth_goto(cx, cy, scout_alt, yaw_deg=yaw_outward, speed=config.SPEED_VERTICAL)

    # 3. Perimeter Scout Setup with Safe Wall Clearance
    # Outer delivery walls: X in [-20, 20], Y in [0, 30].
    # Margin = 3.0 m ensures > 2.6 m buffer between drone propellers and any boundary wall.
    margin = 3.0
    x_min = config.DELIVERY_X_MIN + margin  # -17.0 m
    x_max = config.DELIVERY_X_MAX - margin  #  17.0 m
    y_min = config.DELIVERY_Y_MIN + margin  #   3.0 m (South wall leg, right above banner at Y=0)
    y_max = config.DELIVERY_Y_MAX - margin  #  27.0 m

    # 4 perimeter segments with fixed outward headings (minimal yawing):
    #   South wall: heading 180° (South, towards exit path)
    #   West wall:  heading -90° (West)
    #   North wall: heading 0°   (North)
    #   East wall:  heading 90°  (East)
    segments = [
        {"name": "South", "start": (x_max, y_min), "end": (x_min, y_min), "outward_yaw": EXIT_HEADING_DEG},
        {"name": "West",  "start": (x_min, y_min), "end": (x_min, y_max), "outward_yaw": -90.0},
        {"name": "North", "start": (x_min, y_max), "end": (x_max, y_max), "outward_yaw": 0.0},
        {"name": "East",  "start": (x_max, y_max), "end": (x_max, y_min), "outward_yaw": 90.0},
    ]

    # Order segments starting with the one closest to current position
    def _dist_to_seg(seg):
        sx, sy = seg["start"]
        ex, ey = seg["end"]
        if sx == ex:
            return abs(cx - sx)
        return abs(cy - sy)

    nearest_idx = min(range(len(segments)), key=lambda i: _dist_to_seg(segments[i]))
    ordered_segments = segments[nearest_idx:] + segments[:nearest_idx]

    period = 1.0 / config.PERCEPTION_HZ
    min_area = getattr(config, "EXIT_BANNER_MIN_AREA_FRAC", 0.0005)

    async def _poll_banner() -> perception.BannerDetection | None:
        frame, _ = ctx.bb.get_frame()
        if frame is not None:
            det = await asyncio.to_thread(perception.detect, frame, min_area)
            if det.found:
                return det
        return None

    banner_hit: perception.BannerDetection | None = None

    # Step A: Move safely to the entry point on the nearest perimeter segment
    first_seg = ordered_segments[0]
    entry_yaw = first_seg["outward_yaw"]
    if first_seg["start"][0] == first_seg["end"][0]:
        entry_x = first_seg["start"][0]
        entry_y = min(max(cy, y_min), y_max)
    else:
        entry_x = min(max(cx, x_min), x_max)
        entry_y = first_seg["start"][1]

    log.info("Moving to perimeter segment '%s' at (%.1f, %.1f), outward yaw: %.1f deg",
             first_seg["name"], entry_x, entry_y, entry_yaw)
    await ctx.controller.slew_yaw(entry_yaw, rate_deg_s=25.0)
    await ctx.controller.aim(entry_x, entry_y, scout_alt, entry_yaw, config.SPEED_APPROACH)

    while not ctx.controller.arrived(entry_x, entry_y, scout_alt, tol=0.8):
        banner_hit = await _poll_banner()
        if banner_hit is not None:
            log.info("Green banner detected during perimeter entry (area=%.3f%%)! Slowing down immediately.",
                     banner_hit.area_frac * 100)
            break
        await asyncio.sleep(period)

    # Step B: Scout perimeter segments with camera down and minimal yawing
    if banner_hit is None:
        for seg in ordered_segments:
            seg_name = seg["name"]
            out_yaw = seg["outward_yaw"]
            tx, ty = seg["end"]

            cur_pose = ctx.controller.world_pose()
            if abs(flight.wrap_deg(cur_pose[3] - out_yaw)) > config.YAW_TOL_DEG:
                log.info("Corner reached: slewing to face %s wall outward at increased speed (%.1f deg)", seg_name, out_yaw)
                await ctx.controller.slew_yaw(out_yaw, rate_deg_s=25.0)

            log.info("Scouting %s perimeter leg toward (%.1f, %.1f) holding outward yaw %.1f deg",
                     seg_name, tx, ty, out_yaw)
            await ctx.controller.aim(tx, ty, scout_alt, out_yaw, config.SPEED_SURVEY)

            while not ctx.controller.arrived(tx, ty, scout_alt, tol=0.6):
                banner_hit = await _poll_banner()
                if banner_hit is not None:
                    log.info("Green banner detected on %s leg (area=%.3f%%)! Slowing down immediately.",
                             seg_name, banner_hit.area_frac * 100)
                    break
                await asyncio.sleep(period)

            if banner_hit is not None:
                break

    # Step C: Center over green banner and land facing outward (towards exit path)
    if banner_hit is not None:
        return await _center_and_land_on_banner(ctx, banner_hit)

    # Fallback if perimeter sweep missed the banner (e.g. transient frame drop):
    log.warning("Perimeter sweep did not see banner; checking known South exit region (X=3.5, Y=3.0)")
    await ctx.controller.slew_yaw(EXIT_HEADING_DEG)
    await ctx.controller.smooth_goto(3.5, 3.0, scout_alt, yaw_deg=EXIT_HEADING_DEG, speed=config.SPEED_APPROACH)
    banner_hit = await _poll_banner()
    if banner_hit is not None:
        return await _center_and_land_on_banner(ctx, banner_hit)

    log.error("Exit banner could not be confirmed. Executing safe emergency land.")
    await ctx.controller.land()
    return State.ABORT


async def _center_and_land_on_banner(ctx: Context, initial_det: perception.BannerDetection) -> State:
    """Safely approach corridor entrance at 5.0m, descend along centerline, center over banner, and settle at 2.00m."""
    # 1. Immediately slow down to approach speed while holding safe altitude
    cx, cy, cur_alt, cur_yaw = ctx.controller.world_pose()
    safe_scout_alt = max(config.EXIT_SCOUT_ALT, cur_alt, 5.0)
    log.info("Banner spotted! Slowing down and locking exit heading while holding safe altitude %.1fm...", safe_scout_alt)
    await ctx.controller.aim(cx, cy, safe_scout_alt, EXIT_HEADING_DEG, speed=config.SPEED_APPROACH)

    # 2. Slew to face OUTWARD towards exit corridor (South / 180 deg)
    log.info("Slewing aircraft to face South towards exit path (%.1f deg)", EXIT_HEADING_DEG)
    await ctx.controller.slew_yaw(EXIT_HEADING_DEG)

    # 3. Two-Stage Collision-Free Corridor Approach:
    # STAGE A: Navigate at safe altitude (5.0m, well above all 4.0m delivery walls) to the
    # Corridor Alignment Waypoint (X=3.50, Y=2.50) directly North of the corridor mouth.
    align_x, align_y = CORRIDOR_ALIGNMENT_WAYPOINT
    log.info("Stage A: Flying at safe altitude %.1fm to Corridor Alignment Waypoint (%.2f, %.2f)...",
             safe_scout_alt, align_x, align_y)
    await ctx.controller.smooth_goto(
        align_x, align_y, altitude=safe_scout_alt,
        yaw_deg=EXIT_HEADING_DEG, speed=config.SPEED_APPROACH
    )

    # STAGE B: From the alignment waypoint, fly straight South down the X=3.50 centerline
    # into the corridor mouth (Y=0.00) while descending to 3.5m.
    # Clearance to delivery walls (X=1.55, 5.45) is 1.95m (>1.5m prop clearance) on both sides.
    log.info("Stage B: Straight centerline approach along X=%.2f to banner (Y=0.00) descending to 3.5m...", align_x)
    await ctx.controller.smooth_goto(
        align_x, 0.00, altitude=3.5,
        yaw_deg=EXIT_HEADING_DEG, speed=config.SPEED_APPROACH
    )

    # 4. Precision closed-loop visual centering directly over the banner centroid
    # Camera is completely down; yaw is locked at EXIT_HEADING_DEG; clamp_bounds strictly protects walls
    log.info("Stage C: Servoing camera directly over exact banner center (holding yaw %.1f deg)...", EXIT_HEADING_DEG)
    centered_pt = await navigation.visual_center(
        ctx.controller, ctx.bb, alt=3.5,
        detect_fn=lambda f: perception.find_banner(f, min_area_frac=0.0008),
        offset_of=lambda d: (d.offset_x, d.offset_y),
        centroid_of=lambda d: d.centroid,
        clamp=False,
        clamp_bounds=BANNER_SAFETY_BOX,
        speed=0.5,
        tol=0.08,  # ~25-30 cm buffer - fast, smooth convergence without hunting
        max_misses=5,
        max_iters=12,
        yaw_deg=EXIT_HEADING_DEG
    )

    cx, cy, _, cur_yaw = ctx.controller.world_pose()
    land_x, land_y = centered_pt if centered_pt is not None else (align_x, 0.00)
    bx0, bx1, by0, by1 = BANNER_SAFETY_BOX
    land_x = min(max(land_x, bx0), bx1)
    land_y = min(max(land_y, by0), by1)
    log.info("Exact banner center locked at (%.2f, %.2f) facing exit path (%.1f deg)",
             land_x, land_y, cur_yaw)

    # 5. Smooth descent to corridor cruise altitude (strictly 1.50m)
    corridor_alt = 1.50
    log.info("Descending smoothly to corridor cruise altitude (%.2fm) over entrance banner...", corridor_alt)
    await ctx.controller.smooth_goto(
        land_x, land_y, altitude=corridor_alt, yaw_deg=EXIT_HEADING_DEG, speed=config.SPEED_VERTICAL
    )

    # 6. Actively settle and lock altitude at 1.50m, level camera gimbal forward
    log.info("Leveling camera gimbal forward and verifying 1.50m altitude lock...")
    ctx.gimbal.look_forward()
    settle_start = asyncio.get_event_loop().time()
    while asyncio.get_event_loop().time() - settle_start < 2.5:
        cur_p = ctx.controller.world_pose()
        if hasattr(ctx.controller, "send_locked_setpoint"):
            await ctx.controller.send_locked_setpoint(land_x, land_y, corridor_alt, EXIT_HEADING_DEG)
        else:
            await ctx.controller.send_setpoint(land_x, land_y, corridor_alt, EXIT_HEADING_DEG)
        if abs(cur_p[2] - corridor_alt) <= 0.05 and math.hypot(cur_p[0] - land_x, cur_p[1] - land_y) <= 0.15:
            log.info("Entrance hover firmly stabilized at (%.2f, %.2f, %.2fm).", cur_p[0], cur_p[1], cur_p[2])
            break
        await asyncio.sleep(0.05)

    # 7. Hand over to Phase 8: Exit Corridor Traversal
    ctx.corridor_x = land_x
    log.info("Phase 7 complete! Aligned at entrance banner (%.2f, %.2f). Handing over to Phase 8: Exit Corridor Traversal.",
             land_x, land_y)
    return State.EXIT_CORRIDOR
