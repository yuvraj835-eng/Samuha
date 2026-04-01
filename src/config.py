# config.py
MAVSDK_SERVER_BIN = "/home/doffy_ubjammy/.local/lib/python3.10/site-packages/mavsdk/bin/mavsdk_server"

# Physics & Swarm Parameters
BUFFER_RADIUS = 1.0  
REPULSION_GAIN = 2.5
TARGET_SPEED = 2.5 
UPDATE_RATE_HZ = 20.0
TAKEOFF_ALTITUDE = 10.0

# Global state for coordination
shared_swarm_telemetry = {}