# utils.py
import math
from .config import BUFFER_RADIUS, REPULSION_GAIN, TARGET_SPEED

def calculate_swarm_velocity(my_port, my_pos, target_ned, shared_telemetry):
    # 1. Target Vector
    vn = target_ned[0] - my_pos[0]
    ve = target_ned[1] - my_pos[1]
    vd = target_ned[2] - my_pos[2]
    
    dist_to_goal = math.sqrt(vn**2 + ve**2 + vd**2)
    
    if dist_to_goal > 0.1:
        vn, ve, vd = (vn/dist_to_goal)*TARGET_SPEED, (ve/dist_to_goal)*TARGET_SPEED, (vd/dist_to_goal)*TARGET_SPEED

    # 2. 3D Repulsion Logic
    for other_port, other_pos in shared_telemetry.items():
        if other_port == my_port: continue 
        
        rel_n, rel_e, rel_d = my_pos[0]-other_pos[0], my_pos[1]-other_pos[1], my_pos[2]-other_pos[2]
        dist = math.sqrt(rel_n**2 + rel_e**2 + rel_d**2)

        if 0.1 < dist < BUFFER_RADIUS:
            push = REPULSION_GAIN / (dist**2)
            vn += (rel_n / dist) * push
            ve += (rel_e / dist) * push
            vd += (rel_d / dist) * push
            
    return vn, ve, vd, dist_to_goal