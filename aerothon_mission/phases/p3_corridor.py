"""Phase 3 — forward corridor traversal on the detected centerline.

Descends to corridor altitude over the detected centerline X (from Phase 2) and flies
north until the known delivery boundary ``DELIVERY_Y_MIN`` — the corridor length isn't
hardcoded, it's "until we cross into the delivery zone". Heading north throughout.
"""

from __future__ import annotations

import logging

from .. import config
from ..lib import navigation
from .runner import Context, State

log = logging.getLogger("aerothon.mission")


async def corridor_forward(ctx: Context) -> State:
    log.info("=== PHASE 3: corridor traversal (forward) ===")
    ctx.viz.set_mode(gray=False, hsv="green")
    ctx.gimbal.look_forward()

    x, y, _, cur_yaw = ctx.controller.world_pose()
    center_x = ctx.corridor_x if ctx.corridor_x is not None else x

    # Lock heading straight North (0.0 deg) before entering corridor
    if abs(cur_yaw) > config.YAW_TOL_DEG:
        log.info("Locking heading straight North (0.0 deg, current %.1f deg)...", cur_yaw)
        await ctx.controller.slew_yaw(0.0)

    # Drop to corridor altitude on the centerline before pressing north.
    await ctx.controller.goto(center_x, y, config.ALT_CORRIDOR, yaw_deg=0.0,
                              speed=config.SPEED_VERTICAL, tol=0.15)
    await navigation.corridor_traverse(ctx.controller, ctx.bb, center_x, heading_deg=0.0)
    return State.ENTER_DELIVERY
