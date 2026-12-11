import asyncio
import json
import logging
import zmq
import zmq.asyncio

log = logging.getLogger("avoidance")

class AvoidanceController:
    def __init__(self):
        self.context = zmq.asyncio.Context()
        self.latest_lidar_distance = float('inf')
        self.latest_vision_edges = 0
        self.latest_left_edges = 0
        self.latest_right_edges = 0
        self._tasks = []

    async def start(self):
        self._tasks.append(asyncio.create_task(self._lidar_loop()))
        self._tasks.append(asyncio.create_task(self._vision_loop()))
        log.info("AvoidanceController started reading ZMQ streams")

    async def _lidar_loop(self):
        sub = self.context.socket(zmq.SUB)
        sub.setsockopt(zmq.CONFLATE, 1)
        sub.connect("tcp://127.0.0.1:5555")
        sub.setsockopt_string(zmq.SUBSCRIBE, "")
        
        while True:
            try:
                msg = await sub.recv_string()
                data = json.loads(msg)
                self.latest_lidar_distance = data.get("distance", float('inf'))
            except Exception as e:
                log.error(f"lidar ZMQ error: {e}")
            await asyncio.sleep(0.01)

    async def _vision_loop(self):
        sub = self.context.socket(zmq.SUB)
        sub.setsockopt(zmq.CONFLATE, 1)
        sub.connect("tcp://127.0.0.1:5556")
        sub.setsockopt_string(zmq.SUBSCRIBE, "")
        
        while True:
            try:
                msg = await sub.recv_string()
                data = json.loads(msg)
                self.latest_vision_edges = data.get("edges_detected", 0)
                self.latest_left_edges = data.get("left_edges", 0)
                self.latest_right_edges = data.get("right_edges", 0)
            except Exception as e:
                log.error(f"vision ZMQ error: {e}")
            await asyncio.sleep(0.01)

    def get_safe_velocity(self, target_vx: float, target_vy: float) -> tuple[float, float]:
        """Apply VFH safety bubble to the desired velocity vector."""
        # If obstacle is close ahead, scale down forward velocity (stop at 0.5m)
        if self.latest_lidar_distance < 1.5:
            if target_vx > 0:
                dist_clear = max(0.0, self.latest_lidar_distance - 0.5)
                target_vx = min(target_vx, dist_clear * 0.5)
                log.warning("VFH: LiDAR proximity (%.2fm). Slowing forward motion.", self.latest_lidar_distance)

        # Vision-based centering: steer away from the wall with more edges
        total_edges = self.latest_left_edges + self.latest_right_edges
        if total_edges > 100:
            diff = float(self.latest_left_edges - self.latest_right_edges)
            # diff > 0 -> more edges on left -> steer right (+vy)
            correction = (diff / total_edges) * 0.8  # Max 0.8 m/s lateral
            target_vy += correction
            
        return target_vx, target_vy

    async def stop(self):
        for task in self._tasks:
            task.cancel()
        self.context.term()
