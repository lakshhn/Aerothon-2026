"""Phase 2 — find the corridor by detecting the green entrance banner (no yaw).

The corridor centerline isn't hardcoded. The drone creeps north from the takeoff spot
with the camera looking down; when the green banner fills enough of the nadir view it
visually centers over it. Once centered, the drone's *own* world-X is the corridor
center — handed to the traversal phase. Holds heading north the whole time (no yaw).
"""

from __future__ import annotations

import asyncio
import logging

from .. import config
from ..lib import perception
from ..lib import navigation
from .runner import Context, State

log = logging.getLogger("aerothon.mission")

_CREEP_RANGE_M = 18.0    # northward search distance before giving up
_BANNER_MIN_FRAC = 0.01


async def find_corridor(ctx: Context) -> State:
    log.info("=== PHASE 2: find corridor via green entrance banner (no yaw) ===")
    ctx.viz.set_mode(gray=False, hsv="green")
    ctx.gimbal.look_down()

    # Align heading straight North (0.0 deg) BEFORE searching, so aircraft is straight
    cur_yaw = ctx.controller.world_pose()[3]
    if abs(cur_yaw) > config.YAW_TOL_DEG:
        log.info("Aligning heading straight North (0.0 deg, current %.1f deg)...", cur_yaw)
        await ctx.controller.slew_yaw(0.0)

    center_x = await _find_and_center_banner(ctx)
    ctx.corridor_x = center_x
    log.info("corridor centerline derived: X=%.2f (heading north)", center_x)
    return State.CORRIDOR_FORWARD


async def _find_and_center_banner(ctx: Context) -> float:
    """Creep north scanning for the banner; on detection center over it and return the
    drone's world-X. Falls back to the current X if the banner is never confirmed.

    The creep is ONE continuous motion (aim at the far north point and poll), so there's
    no move-stop-move stutter while searching.
    """
    x, y, _, _ = ctx.controller.world_pose()
    goal_y = y + _CREEP_RANGE_M
    alt = config.ALT_QR_SCAN
    period = 1.0 / config.PERCEPTION_HZ
    await ctx.controller.aim(x, goal_y, alt, config.SURVEY_HEADING_DEG, config.SPEED_APPROACH)
    while not ctx.controller.arrived(x, goal_y, alt):
        frame, _ = ctx.bb.get_frame()
        if frame is not None:
            det = await asyncio.to_thread(perception.detect, frame)
            if det.found and det.area_frac >= _BANNER_MIN_FRAC:
                log.info("banner seen (area=%.2f%%) — centering", det.area_frac * 100)
                return await _center_over_banner(ctx)
        await asyncio.sleep(period)
    log.warning("banner not confirmed — using current X as corridor center")
    return ctx.controller.world_pose()[0]


async def _center_over_banner(ctx: Context) -> float:
    """Visual-servo the green banner under the nadir camera (miss-tolerant); return X."""
    await navigation.visual_center(
        ctx.controller, ctx.bb, config.ALT_QR_SCAN,
        detect_fn=lambda f: (d if (d := perception.detect(f)).found else None),
        offset_of=lambda d: (d.offset_x, d.offset_y),
        centroid_of=lambda d: d.centroid,
        clamp=False,   # entrance banner is south of the delivery zone — don't clamp north
        tol=0.12,
        speed=config.SPEED_APPROACH,
        yaw_deg=0.0)
    return ctx.controller.world_pose()[0]
