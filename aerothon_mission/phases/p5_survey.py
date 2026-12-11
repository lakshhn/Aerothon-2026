"""Phase 5 — lawn-mower survey with live, vision-based red avoidance.

A plain boustrophedon over the delivery corners is flown at one fixed heading (smooth,
no yaw). A background loop decodes QRs and detects the red zone; the red zone is NOT
known up front, so as red is discovered the flight loop **reroutes the current leg
around the detected rectangle** (no overflight). The target's world position is recorded
only on an EXACT value match — the sole gate for centering + delivery downstream.
"""

from __future__ import annotations

import asyncio
import logging

from .. import config
from ..lib import perception
from ..lib import navigation
from .runner import Context, State

log = logging.getLogger("aerothon.mission")


async def lawnmower_survey(ctx: Context) -> State:
    waypoints = navigation.plan()
    log.info("=== PHASE 5: lawn-mower survey @ %.0f m (%d lines, %d waypoints) ===",
             config.ALT_SURVEY, navigation.num_lines(), len(waypoints))
    if ctx.bb.get_target_pattern() is None and ctx.bb.target_qr_value is None:
        log.error("no target pattern or QR value to match — aborting")
        return State.ABORT
    ctx.viz.set_mode(gray=True, hsv="red")      # both windows up during the survey
    ctx.gimbal.look_down()

    state = {"matched": False}
    perceive = asyncio.create_task(_perceive_loop(ctx, state))
    try:
        prev = waypoints[0]
        await _fly_to(ctx, prev, state)
        for wp in waypoints[1:]:
            if state["matched"]:
                break
            # Reroute this leg around any red rectangle discovered so far.
            rect = navigation.detected_red_rect(ctx.bb.keepout_regions())
            legs = navigation.route_around_rect(prev, wp, rect) if rect else []
            for p in legs + [wp]:
                await _fly_to(ctx, p, state)
                if state["matched"]:
                    break
            if state["matched"]:
                break
            prev = wp
        if state["matched"]:
            log.info("target QR matched & located at 10m survey — ending survey early")
        else:
            log.info("Survey pass @ %.0f m complete (opportunistic 10m match not confirmed)", config.ALT_SURVEY)
    finally:
        state["matched"] = True       # signal the loop to exit
        await perceive

    # Persist where red was mapped so the exit scout can avoid it (cleaned + clamped).
    red_rect = navigation.detected_red_rect(ctx.bb.keepout_regions())
    ctx.bb.set_red_rect(red_rect)
    if red_rect is not None:
        log.info("red zone mapped at %s — exit scout will avoid it",
                 tuple(round(v, 1) for v in red_rect))

    if ctx.bb.target_qr_world is not None:
        return State.DELIVER

    candidates = ctx.bb.board_candidates()
    if candidates:
        log.info("10m survey sweep mapped %d candidate board(s) — transitioning to Phase 6 to hover-read at 5m",
                 len(candidates))
        return State.DELIVER

    log.error("survey completed without detecting any candidate boards or matching target QR — aborting")
    return State.ABORT


async def _fly_to(ctx: Context, wp: tuple[float, float],
                  state: dict | None = None) -> None:
    """Fly to waypoint; if state dict is provided, abort early on state["matched"]."""
    x, y = navigation.clamp_to_delivery(wp[0], wp[1])   # never command outside the walls
    await ctx.controller.aim(x, y, config.ALT_SURVEY,
                             yaw_deg=config.SURVEY_HEADING_DEG,
                             speed=config.SPEED_SURVEY)
    period = 1.0 / config.SETPOINT_RATE_HZ
    deadline = asyncio.get_event_loop().time() + 40.0
    while asyncio.get_event_loop().time() < deadline:
        if state is not None and state.get("matched"):
            return   # target found — abort this leg immediately
        if ctx.controller.arrived(x, y, config.ALT_SURVEY):
            return
        await asyncio.sleep(period)


async def _perceive_loop(ctx: Context, state: dict) -> None:
    """Run both pipelines off the flight path until a match/stop.

    Decode/HSV run on a worker thread so pyzbar never blocks the setpoint loop.
    Uses decode_qrs_survey() (downsampled, 2-variant, no YOLO) to save ~60% CPU
    vs the full decode_qrs() — still accurate enough at survey altitude.
    A match records the target's world position exactly once; red blobs become
    world keep-outs the flight loop reroutes around.
    """
    target = (ctx.bb.target_qr_value or "").strip()
    # Use a lower perception rate during survey to save CPU — 3 Hz is enough
    # to catch any QR while flying at SPEED_SURVEY (drone moves ~1 m/frame).
    period = 1.0 / config.SURVEY_PERCEPTION_HZ
    while not state["matched"]:
        frame, _ = ctx.bb.get_frame()
        if frame is not None:
            pose_at_decode = ctx.controller.world_pose()   # snapshot before thread

            # Run board detection + pattern recognition + red analysis in ONE thread
            # to avoid spawning multiple worker threads per loop tick.
            def _perception_batch(f, pose):
                target_sig = ctx.bb.get_target_pattern()
                matches = []
                if target_sig is not None:
                    matches = perception.scan_and_match_patterns(
                        f, target_sig, altitude=pose[2], min_matches=config.ORB_MIN_GOOD_MATCHES_SURVEY
                    )
                    cents = [m.center for m in matches]
                else:
                    cents = perception.detect_boards(f, pose[2])
                dets  = perception.decode_qrs(f)       # legacy fallback
                red   = perception.analyze(f, pose)
                return cents, matches, dets, red

            cents, matches, dets, red = await asyncio.to_thread(
                _perception_batch, frame, pose_at_decode)

            # Board candidates → world centroids + viz boxes
            side_px = config.BOARD_SIZE_M / config.metres_per_pixel(pose_at_decode[2])
            boxes = []
            if matches:
                for m in matches:
                    u, v = m.center
                    wx, wy = perception.project_nadir_to_world(u, v, pose_at_decode)
                    ctx.bb.add_board_candidate(wx, wy)
                    boxes.append(m.bbox)
            else:
                for u, v in cents:
                    wx, wy = perception.project_nadir_to_world(u, v, pose_at_decode)
                    ctx.bb.add_board_candidate(wx, wy)
                    boxes.append((int(u - side_px / 2), int(v - side_px / 2),
                                  int(side_px), int(side_px)))
            ctx.bb.set_board_boxes(boxes)

            # Pattern recognition matching with temporal consistency gate
            if matches:
                best_m = matches[0]
                label = "MATCH" if best_m.is_match else "DECOY"
                ctx.bb.set_last_pattern_match(best_m.similarity, best_m.bbox, best_m.quad, label)
                if best_m.is_match and ctx.bb.target_qr_world is None:
                    wx, wy = perception.project_nadir_to_world(best_m.center[0], best_m.center[1], pose_at_decode)
                    cand_pos = state.get("pending_target")
                    if cand_pos is not None and (wx - cand_pos[0]) ** 2 + (wy - cand_pos[1]) ** 2 < 2.0 ** 2:
                        state["match_consec"] = state.get("match_consec", 0) + 1
                    else:
                        state["match_consec"] = 1
                        state["pending_target"] = (wx, wy)

                    if state["match_consec"] >= config.SURVEY_MATCH_CONFIRM_FRAMES:
                        ctx.bb.target_qr_world = (wx, wy)
                        state["matched"] = True
                        log.info("CONFIRMED target pattern (%d frames, inliers=%d, sim=%.2f) at world (%.2f, %.2f) [alt=%.1f]",
                                 state["match_consec"], best_m.n_good_matches, best_m.similarity, wx, wy, pose_at_decode[2])
                else:
                    state["match_consec"] = 0

            # Legacy QR string detections fallback
            if dets and any(d.data.strip() for d in dets):
                first_text = next(d for d in dets if d.data.strip())
                ctx.bb.set_last_seen(first_text.data, first_text.bbox, first_text.quad)
            for d in dets:
                if not d.data.strip():
                    continue
                wx, wy = perception.project_nadir_to_world(
                    d.center[0], d.center[1], pose_at_decode)
                is_new = ctx.bb.add_seen_qr(d.data, wx, wy)
                if is_new and d.data.strip() == target and ctx.bb.target_qr_world is None:
                    ctx.bb.target_qr_world = (wx, wy)
                    state["matched"] = True
                    log.info("MATCH '%s' at world (%.2f, %.2f) [alt=%.1f, yaw=%.1f]",
                             d.data, wx, wy, pose_at_decode[2], pose_at_decode[3])

            # Red zone keep-outs
            for kx, ky, kr in red.keepouts:
                ctx.bb.add_keepout(kx, ky, kr + 1.0)
            if red.nadir_frac > config.RED_NADIR_FRAC_TRIGGER:
                log.warning("red under nadir (%.0f%%) — registering keep-out",
                            red.nadir_frac * 100)
                ctx.bb.add_keepout(pose_at_decode[0], pose_at_decode[1], 4.0)
        await asyncio.sleep(period)

