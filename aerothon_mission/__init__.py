"""Aerothon 2026 autonomous SkyScan mission (Phase 1).

Modular PX4/Gazebo autonomy: MAVSDK-Python for flight and a Gazebo-Transport node
for the Arducam / rangefinder / gimbal (NO ROS in the loop), sharing a thread-safe
blackboard. See README.md for the run procedure and the mission flow.

NOTE: the gz Python message stubs (gz.msgs10.*_pb2) are generated with an old
protoc and only load under protobuf's pure-Python runtime, while MAVSDK needs a
modern protobuf. Forcing the pure-Python implementation here — before any submodule
imports protobuf — lets both share one interpreter. ``setdefault`` so an explicit
override from the shell still wins.
"""

import os as _os

_os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")

__version__ = "0.3.0"
