"""Mission state: the shared Context, the State enum, and the sequential runner.

Each phase is an ``async`` function ``(Context) -> State``; the runner maps states to
handlers and runs them in order until ``DONE`` or ``ABORT`` (aborting lands for safety).
The phase modules import ``Context``/``State`` from here; the handler map is built with
local imports inside ``run`` so there is no import cycle.
"""

from __future__ import annotations

import asyncio
import logging
from dataclasses import dataclass
from enum import Enum, auto

from ..lib.camera import GzIO
from ..lib.flight import FlightController
from ..lib.perception import Gimbal
from ..lib.viz import Viz

log = logging.getLogger("aerothon.fsm")


class State(Enum):
    TAKEOFF_SCAN = auto()
    FIND_BANNER = auto()
    CORRIDOR_FORWARD = auto()
    ENTER_DELIVERY = auto()
    SURVEY = auto()
    DELIVER = auto()
    PERIMETER = auto()
    EXIT_CORRIDOR = auto()
    DONE = auto()
    ABORT = auto()


@dataclass
class Context:
    controller: FlightController
    io: GzIO
    gimbal: Gimbal
    viz: Viz
    # Discovered in flight (not hardcoded): the corridor centerline X derived from the
    # entrance banner, handed from the find-corridor phase to the traversal phase.
    corridor_x: float | None = None
    avoidance: "AvoidanceController" = None
    failsafe: "FailsafeManager" = None

    @property
    def bb(self):
        return self.io.bb


NEXT_STATE_MAP = {
    State.TAKEOFF_SCAN: State.FIND_BANNER,
    State.FIND_BANNER: State.CORRIDOR_FORWARD,
    State.CORRIDOR_FORWARD: State.ENTER_DELIVERY,
    State.ENTER_DELIVERY: State.SURVEY,
    State.SURVEY: State.DELIVER,
    State.DELIVER: State.PERIMETER,
    State.PERIMETER: State.EXIT_CORRIDOR,
    State.EXIT_CORRIDOR: State.DONE,
}


def _handlers() -> dict:
    from .p1_takeoff_scan import takeoff_scan_qr
    from .p2_find_corridor import find_corridor
    from .p3_corridor import corridor_forward
    from .p4_enter import enter_delivery_ascend
    from .p5_survey import lawnmower_survey
    from .p6_deliver import match_and_deliver
    from .p7_perimeter_scout import perimeter_scout
    from .p8_exit_corridor import exit_corridor
    return {
        State.TAKEOFF_SCAN: takeoff_scan_qr,
        State.FIND_BANNER: find_corridor,
        State.CORRIDOR_FORWARD: corridor_forward,
        State.ENTER_DELIVERY: enter_delivery_ascend,
        State.SURVEY: lawnmower_survey,
        State.DELIVER: match_and_deliver,
        State.PERIMETER: perimeter_scout,
        State.EXIT_CORRIDOR: exit_corridor,
    }


async def run(ctx: Context, start: State = State.TAKEOFF_SCAN) -> State:
    handlers = _handlers()
    state = start
    try:
        while state not in (State.DONE, State.ABORT):
            log.info("--> state %s", state.name)
            if ctx.failsafe:
                ctx.failsafe.reset_phase_events()

            phase_task = asyncio.create_task(handlers[state](ctx))

            if ctx.failsafe:
                skip_task = asyncio.create_task(ctx.failsafe.skip_phase_event.wait())
                done, pending = await asyncio.wait(
                    [phase_task, skip_task],
                    return_when=asyncio.FIRST_COMPLETED
                )

                if skip_task in done:
                    # Ground operator forced phase skip
                    phase_task.cancel()
                    try:
                        await phase_task
                    except asyncio.CancelledError:
                        pass
                    next_st = NEXT_STATE_MAP.get(state, State.DONE)
                    log.warning(">>> [FAILSAFE] Phase %s forced skip by ground operator -> advancing to %s <<<",
                                state.name, next_st.name)
                    state = next_st
                    continue
                else:
                    # Phase finished normally
                    skip_task.cancel()
                    state = phase_task.result()
            else:
                state = await phase_task
    except Exception:  # noqa: BLE001
        log.exception("phase raised — aborting")
        state = State.ABORT

    if state == State.ABORT:
        log.error("mission ABORTED — landing for safety")
        try:
            await ctx.controller.land()
        except Exception:  # noqa: BLE001
            log.exception("emergency land failed")
    return state
