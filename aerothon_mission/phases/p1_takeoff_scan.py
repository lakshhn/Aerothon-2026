"""Phase 1 — takeoff + ACTIVE start-QR scan (no hardcoded QR position).

The drone doesn't know where the start QR is, but it's right below the takeoff spot. So
the decode loop is started **during the climb** (frames stream the whole time): the value
is usually read before the drone even reaches altitude. Once at altitude it waits at most
``QR_SCAN_SETTLE_S`` for that value and proceeds — no long hover. Only if it's still
undecoded does it fall back to an expanding search from its own position.
"""

from __future__ import annotations

import asyncio
import logging
import numpy as np

from .. import config
from ..lib import perception
from .runner import Context, State

log = logging.getLogger("aerothon.mission")


async def takeoff_scan_qr(ctx: Context) -> State:
    log.info("=== PHASE 1: takeoff + active start-QR scan ===")
    ctx.viz.set_mode(gray=True, hsv="green")
    ctx.gimbal.look_down()

    # 1) Takeoff to scan altitude FIRST (5.0m).
    # NEVER scan or capture while on the ground (alt=0m) — on the ground the camera
    # only sees the drone's landing gear & ground shadow!
    await ctx.controller.arm_and_takeoff(config.ALT_QR_SCAN)
    await ctx.controller.start_offboard()

    # 2) Start perception loop now that drone is hovering at 5m with full 11m nadir FOV
    result: dict = {}
    stop = asyncio.Event()
    decoder = asyncio.create_task(_decode_loop(ctx, result, stop))
    try:
        value = await _await_value_or_search(ctx, result, stop)
    finally:
        stop.set()
        await decoder

    if "pattern" in result:
        sig = result["pattern"]
        ctx.bb.set_target_pattern(sig)
        log.info("start QR pattern captured -> target pattern stored (contrast std=%.1f)", float(np.std(sig.raw_patch)))
    elif value is not None:
        ctx.bb.target_qr_value = value
        log.info("start QR decoded -> target id = '%s'", value)
    else:
        log.error("start QR not found after active search — aborting")
        return State.ABORT
    return State.FIND_BANNER


async def _await_value_or_search(ctx: Context, result: dict, stop: asyncio.Event) -> str | None:
    """At altitude: give the (already-running) decoder a short settle to deliver the value;
    only if it doesn't, fly the expanding search. Keeps the post-altitude hover to ~3-4 s.

    HARD GATE: this never returns until a QR value is decoded (or the overall safety
    deadline ``QR_SCAN_TIMEOUT_S`` is hit, which aborts the mission). The corridor is
    never entered without a recorded start-QR value — so it keeps re-running the
    expanding search, dropping a little altitude each pass for a closer look, until the
    decoder reads one.
    """
    loop = asyncio.get_event_loop()
    settle = loop.time() + config.QR_SCAN_SETTLE_S
    while loop.time() < settle:
        if "value" in result:
            return result["value"]
        await asyncio.sleep(0.1)
    if "value" in result:
        return result["value"]

    deadline = loop.time() + config.QR_SCAN_TIMEOUT_S
    alt = config.ALT_QR_SCAN
    attempt = 0
    while not stop.is_set() and loop.time() < deadline:
        attempt += 1
        log.info("start QR not decoded yet — expanding search pass %d @ %.1f m", attempt, alt)
        await _active_qr_search(ctx, result, stop, alt, deadline)
        if "value" in result:
            return result["value"]
        # Drop a little for a closer look next pass (QR on the ground reads better lower),
        # but stay safely above the corridor ceiling.
        alt = max(config.ALT_CORRIDOR_CEILING + 0.5, alt - 1.0)
    return result.get("value")


def _search_points(cx: float, cy: float) -> list[tuple[float, float]]:
    """Grid around the drone's *current* position, nearest-first (expanding search).

    The first point is where the drone already is, so it scans there immediately before
    moving outward — the start QR is right beneath the takeoff spot, so it usually
    resolves at once.
    """
    n = max(1, int(config.QR_SEARCH_HALF / config.QR_SEARCH_STEP))
    pts = [(cx + i * config.QR_SEARCH_STEP, cy + j * config.QR_SEARCH_STEP)
           for i in range(-n, n + 1) for j in range(-n, n + 1)]
    pts.sort(key=lambda p: (p[0] - cx) ** 2 + (p[1] - cy) ** 2)
    return pts


async def _decode_loop(ctx: Context, result: dict, stop: asyncio.Event) -> None:
    """Capture start pattern signature (or decode value) in background; record and stop."""
    period = 1.0 / config.PERCEPTION_HZ
    while not stop.is_set():
        # Altitude safety interlock: NEVER capture while on the ground or during initial lift!
        pose = ctx.controller.world_pose()
        if pose[2] < config.ALT_QR_SCAN - 1.2:
            await asyncio.sleep(period)
            continue

        frame, _ = ctx.bb.get_frame()
        if frame is not None:
            # 1) Pattern recognition: capture verified visual signature
            sig = await asyncio.to_thread(perception.capture_start_pattern, frame, pose[2])
            if sig is not None:
                ctx.bb.set_target_pattern(sig)
                ctx.bb.set_last_seen("PATTERN_CAPTURED", (0, 0, 0, 0), None)
                result.setdefault("pattern", sig)
                result.setdefault("value", sig.label)
                stop.set()
                return

            # 2) Fallback to legacy string decode if start pattern has encoded text
            dets = await asyncio.to_thread(perception.decode_qrs, frame)
            if dets and any(d.data.strip() for d in dets):
                first_text = next(d for d in dets if d.data.strip())
                ctx.bb.set_last_seen(first_text.data, first_text.bbox, first_text.quad)
                result.setdefault("value", first_text.data)
                stop.set()
                return
        await asyncio.sleep(period)


async def _active_qr_search(ctx: Context, result: dict, stop: asyncio.Event,
                            alt: float, deadline: float) -> str | None:
    """Fly ONE expanding-search pass from the current pose (fixed heading, gimbal down) at
    ``alt`` while the (already-running) decode loop watches; bail the instant a QR is read
    (``stop`` set) or the overall ``deadline`` is reached."""
    loop = asyncio.get_event_loop()
    cx, cy, _, _ = ctx.controller.world_pose()
    for x, y in _search_points(cx, cy):
        if stop.is_set() or loop.time() > deadline:
            break
        await ctx.controller.goto(x, y, alt, yaw_deg=0.0,
                                  speed=config.SPEED_APPROACH, tol=0.4, timeout=12.0)
    return result.get("value")
