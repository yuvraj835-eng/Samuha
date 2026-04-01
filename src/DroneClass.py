# drone_engine.py
import asyncio
import subprocess
from mavsdk import System
from mavsdk.offboard import VelocityNedYaw, OffboardError
from .config import MAVSDK_SERVER_BIN, shared_swarm_telemetry, TAKEOFF_ALTITUDE, UPDATE_RATE_HZ
from .utils import calculate_swarm_velocity

class Drone:
    def __init__(self, port, target_ned):
        self.port = port
        self.target_ned = target_ned
        self.sdk_port = port + 40000
        self.drone = System(mavsdk_server_address="localhost", port=self.sdk_port)
        self.server_proc = None

    async def run(self):
        self.server_proc = subprocess.Popen(
            [MAVSDK_SERVER_BIN, f"udp://:{self.port}", "-p", str(self.sdk_port)],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
        
        tele_task = None  # Define outside so finally block can see it
        
        try:
            await self.drone.connect()
            print(f"[{self.port}] Connected.")

            # Telemetry Task
            async def update_tele():
                async for pos in self.drone.telemetry.position_velocity_ned():
                    shared_swarm_telemetry[self.port] = [pos.position.north_m, pos.position.east_m, pos.position.down_m]
            
            tele_task = asyncio.create_task(update_tele())

            print(f"[{self.port}] Waiting for GPS and Home position lock...")
            async for health in self.drone.telemetry.health():
                if health.is_global_position_ok and health.is_home_position_ok:
                    print(f"[{self.port}] Health check passed.")
                    break
                await asyncio.sleep(1)

            # --- NEW: RESET STATE MACHINE ---
            # Drones get stuck in 'LAND' mode. Let's switch to 'HOLD' first.
            try:
                await self.drone.action.hold()
                await asyncio.sleep(1) # Give it a second to switch modes
            except Exception:
                pass # If it's already disarmed on the ground, it might reject this, which is fine.
            # ---------------------------------

            # Check if drone is already armed before sending command
            async for is_armed in self.drone.telemetry.armed():
                if is_armed:
                    print(f"[{self.port}] Drone is already armed. Skipping arming step.")
                else:
                    print(f"[{self.port}] Attempting to arm...")
                    try:
                        await self.drone.action.arm()
                    except Exception as e:
                        print(f"[{self.port}] Arming failed: {e}")
                        return  # Falls through to finally block for clean shutdown!
                break 

            # Mission Flow
            await self.drone.action.set_takeoff_altitude(TAKEOFF_ALTITUDE)
            await self.drone.action.takeoff()
            await asyncio.sleep(8)

            await self.drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
            await self.drone.offboard.start()

            while True:
                my_pos = shared_swarm_telemetry.get(self.port)
                if not my_pos:
                    await asyncio.sleep(0.1); continue

                vn, ve, vd, dist = calculate_swarm_velocity(self.port, my_pos, self.target_ned, shared_swarm_telemetry)
                await self.drone.offboard.set_velocity_ned(VelocityNedYaw(vn, ve, vd, 0))

                if dist < 1.0:
                    break
                await asyncio.sleep(1/UPDATE_RATE_HZ)

            await self.drone.action.land()
            print(f"[{self.port}] Landing initiated.")

            print(f"[{self.port}] Waiting for drone to auto-disarm...")
            async for is_armed in self.drone.telemetry.armed():
                if not is_armed:
                    print(f"[{self.port}] Drone successfully disarmed.")
                    break
                await asyncio.sleep(1)

        finally:
            # CLEANUP: Kill telemetry task before shutting down server
            if tele_task is not None:
                tele_task.cancel()
                try:
                    await tele_task
                except asyncio.CancelledError:
                    pass
            
            print(f"[{self.port}] Shutting down MAVSDK server.")
            self.server_proc.terminate()