"""Phase 6 — identify the target board, then deliver to it.

The survey scans at 10 m, where a 1 m QR is too small to decode, so it only DETECTS the
boards. This phase reads them: if the target wasn't already decoded from altitude, it
visits each detected board, descends to 5 m (where the QR is ~4 px/module and decodes),
and reads it until the one matching the start-QR value is found. It then fine-centers that
board under the nadir camera, lowers the payload (simulated pulley) and releases, then
climbs out. One fixed heading throughout (no yaw).
"""

from __future__ import annotations

import asyncio
import logging

from .. import config
from ..lib import perception
from ..lib import navigation
from .runner import Context, State

log = logging.getLogger("aerothon.mission")


def _nearest_center(dets):
    """The decoded QR closest to the image centre (one board per board-hover at 5 m)."""
    cx, cy = config.IMG_W / 2.0, config.IMG_H / 2.0
    return min(dets, key=lambda d: (d.center[0] - cx) ** 2 + (d.center[1] - cy) ** 2)


async def _read_board(ctx: Context, target: str) -> tuple[float, float] | None:
    """Hover-read the board(s) under the nadir camera at 5 m for up to the read timeout.

    Evaluates visual pattern similarity against target_pattern (or decodes strings);
    updates the gray window with the centred board's value; returns the clamped world point
    of the TARGET the moment it is verified, else None when the timeout lapses.
    """
    loop = asyncio.get_event_loop()
    period = 1.0 / config.PERCEPTION_HZ
    deadline = loop.time() + config.IDENTIFY_READ_TIMEOUT_S
    target_sig = ctx.bb.get_target_pattern()
    while loop.time() < deadline:
        frame, _ = ctx.bb.get_frame()
        if frame is not None:
            pose = ctx.controller.world_pose()
            if target_sig is not None:
                matches = await asyncio.to_thread(
                    perception.scan_and_match_patterns,
                    frame, target_sig, config.ALT_DELIVERY_HOVER,
                    min_matches=config.ORB_MIN_GOOD_MATCHES_DELIVERY
                )
                if matches:
                    best = matches[0]
                    label = "MATCH" if best.is_match else "DECOY"
                    ctx.bb.set_last_pattern_match(best.similarity, best.bbox, best.quad, label)
                    if best.is_match:
                        wx, wy = perception.project_nadir_to_world(best.center[0], best.center[1], pose)
                        log.info("VERIFIED target pattern (matches=%d, sim=%.2f) at world (%.1f, %.1f)",
                                 best.n_good_matches, best.similarity, wx, wy)
                        return navigation.clamp_to_delivery(wx, wy)
                    log.info("board pattern matches=%d (decoy, below threshold %d)",
                             best.n_good_matches, config.ORB_MIN_GOOD_MATCHES_DELIVERY)
            else:
                # Legacy string fallback
                dets = await asyncio.to_thread(perception.decode_qrs, frame)
                if not dets:
                    dets = await asyncio.to_thread(perception.decode_qr_upscaled, frame)
                if dets:
                    best = _nearest_center(dets)
                    ctx.bb.set_last_seen(best.data, best.bbox, best.quad)
                    for d in dets:
                        if d.data.strip() == target:
                            wx, wy = perception.project_nadir_to_world(
                                d.center[0], d.center[1], pose)
                            log.info("READ target '%s' at world (%.1f, %.1f)", d.data, wx, wy)
                            return navigation.clamp_to_delivery(wx, wy)
                    log.info("board reads '%s' (not target '%s')", best.data, target)
        await asyncio.sleep(period)
    return None


async def _identify_target(ctx: Context) -> bool:
    """Visit each detected board nearest-first, descend to 5 m, and read it until the
    target value is found. Sets ``target_qr_world`` and returns True on success."""
    target = (ctx.bb.target_qr_value or "").strip()
    x0, y0, _, _ = ctx.controller.world_pose()
    cands = sorted(ctx.bb.board_candidates(),
                   key=lambda p: (p[0] - x0) ** 2 + (p[1] - y0) ** 2)
    log.info("identifying target among %d detected board(s) (read at %.1f m)",
             len(cands), config.ALT_DELIVERY_HOVER)
    for i, (cx, cy) in enumerate(cands):
        gx, gy = navigation.clamp_to_delivery(cx, cy)
        log.info("board %d/%d at (%.1f, %.1f) — descending to read", i + 1, len(cands), gx, gy)
        await ctx.controller.smooth_goto(gx, gy, config.ALT_SURVEY,
                                  yaw_deg=config.SURVEY_HEADING_DEG, speed=config.SPEED_APPROACH)
        await ctx.controller.smooth_goto(gx, gy, config.ALT_DELIVERY_HOVER,
                                  yaw_deg=config.SURVEY_HEADING_DEG, speed=config.SPEED_VERTICAL)
        hit = await _read_board(ctx, target)
        if hit is not None:
            ctx.bb.target_qr_world = hit
            return True
        await ctx.controller.smooth_goto(gx, gy, config.ALT_SURVEY,
                                  yaw_deg=config.SURVEY_HEADING_DEG, speed=config.SPEED_VERTICAL)
    return False


async def match_and_deliver(ctx: Context) -> State:
    log.info("=== PHASE 6: identify + deliver to target QR ===")
    ctx.viz.set_mode(gray=True, hsv="red")
    ctx.bb.set_board_boxes([])   # drop the survey-altitude board boxes (wrong scale at 5 m)

    # The survey only DETECTED boards at 10 m; read them at 5 m to find the target (unless
    # it was already decoded opportunistically from altitude).
    if ctx.bb.target_qr_world is None:
        if not await _identify_target(ctx):
            log.error("descended over every detected board but none matched the target — aborting")
            return State.ABORT

    tx, ty = navigation.clamp_to_delivery(*ctx.bb.target_qr_world)
    await ctx.controller.smooth_goto(tx, ty, config.ALT_SURVEY,
                              yaw_deg=config.SURVEY_HEADING_DEG, speed=config.SPEED_DELIVERY)

    # Descend over the target FIRST (to the hover altitude), then center: the QR is tiny
    # and rarely decodes from survey altitude, so centering up high just missed and bailed.
    log.info("descending to %.1f m over target before centering", config.ALT_DELIVERY_HOVER)
    await ctx.controller.smooth_goto(tx, ty, config.ALT_DELIVERY_HOVER,
                              yaw_deg=config.SURVEY_HEADING_DEG, speed=config.SPEED_VERTICAL)
    tx, ty = await _visual_center(ctx, tx, ty)

    # HARD DELIVERY SAFETY GATE:
    # Before paying out cable, verify with 100% confidence that the object directly beneath
    # the nadir camera is a confirmed target QR board. NEVER drop payload on a shadow or flat ground!
    target = (ctx.bb.target_qr_value or "").strip()
    verified_pt = await _read_board(ctx, target)
    if verified_pt is None:
        log.error("DELIVERY REJECTED: Candidate at (%.1f, %.1f) failed close-in 5m verification (shadow/decoy) — PAYLOAD NOT RELEASED!", tx, ty)
        ctx.bb.target_qr_world = None
        # Fall back to inspecting other detected candidate boards
        if await _identify_target(ctx):
            return await match_and_deliver(ctx)
        log.error("no candidate boards verified — aborting mission")
        return State.ABORT

    tx, ty = verified_pt
    log.info("PAYLOAD RELEASE AUTHORIZED: Confirmed target QR at (%.1f, %.1f)", tx, ty)

    # Controlled-pulley lower + release. No winch joint exists in this sim model, so the
    # mechanism is a timed hold ("cable paying out") + a release log — the clean hardware
    # seam where a real build drives the winch servo + ground-contact sensing.
    log.info("lowering payload via pulley (simulated, %.0fs)...", config.DELIVERY_LOWER_TIME_S)
    
    # Active offboard keep-alive loop to prevent timeout during the hover
    iterations = int(config.DELIVERY_LOWER_TIME_S / 0.1)
    for _ in range(iterations):
        await ctx.controller.set_velocity_body(0.0, 0.0, 0.0, 0.0)
        await asyncio.sleep(0.1)
        
    log.info("payload released at target (%.1f, %.1f)", tx, ty)

    # Delivery done: gray window no longer needed; HSV stays, switched to green for scout.
    ctx.viz.set_mode(gray=False, hsv="green")
    await ctx.controller.smooth_goto(tx, ty, config.ALT_POST_DELIVERY,
                              yaw_deg=config.SURVEY_HEADING_DEG, speed=config.SPEED_VERTICAL)
    return State.PERIMETER


async def _visual_center(ctx: Context, tx: float, ty: float) -> tuple[float, float]:
    """Servo the matched QR under the nadir camera at hover altitude (miss-tolerant).

    Uses the shared visual-servo loop, which keeps trying through transient missed
    decodes instead of bailing on the first — the QR window shows the live MATCH + box.
    """
    target = ctx.bb.target_qr_value
    target_sig = ctx.bb.get_target_pattern()
    if target_sig is not None:
        def _match_detector(f):
            matches = perception.scan_and_match_patterns(
                f, target_sig, altitude=config.ALT_DELIVERY_HOVER,
                min_matches=config.ORB_MIN_GOOD_MATCHES_DELIVERY
            )
            if matches and matches[0].is_match:
                return matches[0]
            return None

        centered = await navigation.visual_center(
            ctx.controller, ctx.bb, config.ALT_DELIVERY_HOVER,
            detect_fn=_match_detector,
            offset_of=lambda m: ((m.center[0] - config.IMG_W / 2.0) / (config.IMG_W / 2.0),
                                (m.center[1] - config.IMG_H / 2.0) / (config.IMG_H / 2.0)),
            centroid_of=lambda m: m.center,
            record=lambda m: ctx.bb.set_last_pattern_match(m.similarity, m.bbox, m.quad, "MATCH"))
    else:
        centered = await navigation.visual_center(
            ctx.controller, ctx.bb, config.ALT_DELIVERY_HOVER,
            detect_fn=lambda f: perception.find_match(f, target),
            offset_of=perception.pixel_offset_norm,
            centroid_of=lambda d: d.center,
            record=lambda d: ctx.bb.set_last_seen(d.data, d.bbox, d.quad))
    if centered is not None:
        tx, ty = centered
    ctx.bb.target_qr_world = (tx, ty)
    return tx, ty
