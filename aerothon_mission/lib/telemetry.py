import asyncio
import json
import os
import time

async def log_telemetry_loop(drone):
    """Mandatory Rulebook Section 13 telemetry logger."""
    run_dir = os.path.expanduser("~/.cache/aerothon_px4_run")
    os.makedirs(run_dir, exist_ok=True)
    log_file = os.path.join(run_dir, "telemetry.json")
    
    # Initialize JSON array
    with open(log_file, "w") as f:
        f.write("[]")
        
    while True:
        try:
            # We don't have direct access to 'drone' (which is actually a FlightController instance)
            # flight.py's FlightController has `world_pose()` -> x, y, alt, yaw
            # and `system.telemetry.flight_mode()`
            # Let's just use world_pose for now.
            x, y, alt, yaw = drone.world_pose()
            
            # Note: drone.system is the MAVSDK System object.
            # We can get mode from flight_mode if needed, but world_pose is easier.
            mode = "OFFBOARD" if drone._offboard_active else "HOLD/LAND"
            
            entry = {
                "timestamp": time.time(),
                "x": x,
                "y": y,
                "alt": alt,
                "yaw": yaw,
                "mode": mode
            }
            
            # Read, append, write (simple for 1Hz)
            with open(log_file, "r") as f:
                try:
                    data = json.load(f)
                except ValueError:
                    data = []
            
            data.append(entry)
            
            with open(log_file, "w") as f:
                json.dump(data, f, indent=2)
                
        except Exception as e:
            pass
            
        await asyncio.sleep(1.0)
