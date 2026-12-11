"""Mission entry point.

Wires the halves together:
* perception + gimbal I/O over **Gazebo Transport** (gz callbacks run on gz threads),
* flight (MAVSDK) on this asyncio loop,
* a blackboard shares frames/range/pose,
* a Viz thread renders the live pipeline windows,

then hands control to the phase runner. On any exit it tears down gz/viz.

The gz Python message stubs only load under protobuf's pure-Python runtime, so we
force that *before* importing anything that pulls protobuf (the package __init__
sets PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION). Run AFTER ``run_arena.sh`` is up:
    python -m aerothon_mission.main      (or use run_mission.sh)
"""

from __future__ import annotations

import asyncio
import logging
import os

from .lib.camera import GzIO
from .lib.flight import FlightController
from .lib.perception import Gimbal
from .lib.viz import Viz
from .phases import Context, State, run


def _setup_logging() -> None:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(name)-20s %(levelname)-7s %(message)s",
        datefmt="%H:%M:%S",
    )


async def _run() -> None:
    log = logging.getLogger("aerothon.main")

    # 1) gz I/O (camera + rangefinder in, gimbal out) — no ROS.
    io = GzIO()
    io.start()
    gimbal = Gimbal(io)
    gimbal.look_forward()

    # 2) Live pipeline windows (grayscale QR + a persistent HSV view). It pulls the
    #    latest frame continuously, so the feed is up before the first phase runs.
    viz = Viz(io.bb)
    viz.set_mode(gray=True, hsv="green")
    viz.start()

    # 3) Flight controller.
    controller = FlightController(os.environ.get("AEROTHON_MAVLINK_URL"))
    await controller.connect()

    # 4) Let perception snapshot the live aircraft pose.
    io.bb.pose_fn = controller.world_pose

    # 5) Wait for the first camera frame so phase 1 isn't blind.
    log.info("waiting for first camera frame...")
    if io.bb.wait_for_frame(timeout=15.0) is None:
        log.warning("no camera frame yet — continuing, perception may be degraded")

    # Start telemetry logger
    from .lib.telemetry import log_telemetry_loop
    asyncio.create_task(log_telemetry_loop(controller))

    # Start Avoidance Controller
    from .lib.avoidance import AvoidanceController
    avoidance = AvoidanceController()
    await avoidance.start()

    # Start Failsafe & Mission Override Manager
    from .lib.failsafe import FailsafeManager
    failsafe = FailsafeManager(controller=controller)
    await failsafe.start()

    ctx = Context(controller=controller, io=io, gimbal=gimbal, viz=viz,
                  avoidance=avoidance, failsafe=failsafe)
    try:
        result = await run(ctx)
        log.info("mission finished in state %s", result.name)
        if result == State.DONE:
            log.info("Mission Complete! All phases 1-8 completed successfully, drone landed at exit banner.")
    finally:
        await controller.close()
        viz.stop()
        io.shutdown()
        await avoidance.stop()
        await failsafe.stop()


def main() -> None:
    _setup_logging()
    try:
        asyncio.run(_run())
    except KeyboardInterrupt:
        logging.getLogger("aerothon.main").info("interrupted by user")


if __name__ == "__main__":
    main()
