"""The seven Phase-1 mission phases + the runner.

Coordinate-free: no phase is told where the start QR, the banner, the corridor, the
red zone or the boards are — it discovers each with the camera. The only arena
coordinates in the whole package are the delivery-zone corners (in ``config``).
Phases hold one heading (north) and lean on the gimbal + translation instead of
yawing, which keeps motion real-drone-smooth.
"""

from .runner import Context, State, run

__all__ = ["Context", "State", "run"]
