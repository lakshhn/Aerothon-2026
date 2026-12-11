"""Phase 4 — enter the delivery zone and ascend to survey altitude.

Nudges a few metres past the known delivery boundary, then climbs straight up to the
survey altitude (no horizontal move during the climb = smooth). Heading north.
"""

from __future__ import annotations

import logging

from .. import config
from .runner import Context, State

log = logging.getLogger("aerothon.mission")


async def enter_delivery_ascend(ctx: Context) -> State:
    log.info("=== PHASE 4: enter delivery zone + ascend to %.0f m ===", config.ALT_SURVEY)
    ctx.viz.set_mode(gray=False, hsv="green")

    x, _, _, _ = ctx.controller.world_pose()
    await ctx.controller.goto(x, config.DELIVERY_Y_MIN + 3.0, config.ALT_CORRIDOR,
                              yaw_deg=config.SURVEY_HEADING_DEG, speed=config.SPEED_CORRIDOR)
    cx, cy, _, _ = ctx.controller.world_pose()
    await ctx.controller.goto(cx, cy, config.ALT_SURVEY,
                              yaw_deg=config.SURVEY_HEADING_DEG, speed=config.SPEED_VERTICAL)
    return State.SURVEY
