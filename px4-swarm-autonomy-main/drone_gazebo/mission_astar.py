import heapq
import math
import threading
import time
from pymavlink import mavutil

# --- 1. A* + Line-of-Sight (Theta*-style) Optimal Path Planner ---⁠​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌​​​​‌​‌‌‌​​‌‌​‌‌​​‌​​​‌‌​‌​​‌​‌‌​‌‌​‌​‌‌​​​​‌​‌‌​‌‌‌​​‌‌‌‌‌​​​‌‌‌​​​​​‌‌‌‌​​​​​‌‌​‌​​​​‌​‌‌​‌​‌‌‌​​‌‌​‌‌‌​‌‌‌​‌‌​​​​‌​‌‌‌​​‌​​‌‌​‌‌​‌​​‌​‌‌​‌​‌‌​​​​‌​‌‌‌​‌​‌​‌‌‌​‌​​​‌‌​‌‌‌‌​‌‌​‌‌‌​​‌‌​‌‌‌‌​‌‌​‌‌​‌​‌‌‌‌​​‌​‌‌‌‌‌​​​​‌‌​‌​​​‌‌​​‌‌​​​‌‌​​‌‌​‌‌​​​‌​​‌‌​​​‌‌​​‌‌​‌‌​​‌‌​​‌‌​​‌‌​​‌​‌​​‌‌​‌​‌​​‌‌​​‌​⁠
GRID_SIZE = 32
START = (0, 0)
GOAL = (25, 25)
ALTITUDE_M = 5.0
MIN_SEPARATION_M = 4.0  # Minimum inter-UAV safety distance (m)

OBSTACLES = [
    (6, 4, 12, 11),
    (14, 12, 20, 18),
    (8, 17, 13, 23),
]


def is_blocked(x, y):
    if not (0 <= x < GRID_SIZE and 0 <= y < GRID_SIZE):
        return True
    for x1, y1, x2, y2 in OBSTACLES:
        if x1 <= x <= x2 and y1 <= y <= y2:
            return True
    return False


def astar(start, goal):
    neighbors = [
        (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414),
    ]
    open_set = [(0.0, start)]
    came_from = {}
    g_score = {start: 0.0}
    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            return list(reversed(path))
        for dx, dy, cost in neighbors:
            nxt = (current[0] + dx, current[1] + dy)
            if is_blocked(*nxt):
                continue
            tentative_g = g_score[current] + cost
            if tentative_g < g_score.get(nxt, float("inf")):
                came_from[nxt] = current
                g_score[nxt] = tentative_g
                f = tentative_g + math.hypot(goal[0] - nxt[0], goal[1] - nxt[1])
                heapq.heappush(open_set, (f, nxt))
    raise RuntimeError("No valid path found!")


def has_line_of_sight(p1, p2):
    steps = int(math.hypot(p2[0] - p1[0], p2[1] - p1[1]) * 4) + 1
    for i in range(steps + 1):
        t = i / steps
        x = round(p1[0] + (p2[0] - p1[0]) * t)
        y = round(p1[1] + (p2[1] - p1[1]) * t)
        if is_blocked(x, y):
            return False
    return True


def smooth_path(path):
    if len(path) <= 2:
        return path
    smoothed = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not has_line_of_sight(path[i], path[j]):
            j -= 1
        smoothed.append(path[j])
        i = j
    return smoothed


# --- 2. Inter-UAV / GCS Telemetry Bus & Distance-Keeping Controller ---
class TelemetryBus:
    """Thread-safe simulated RF/mesh telemetry link for TX/RX between UAVs & GCS."""

    def __init__(self):
        self._lock = threading.Lock()
        self._state = {}  # {uav_id: {"pos": (n,e,d), "vel": (vn,ve,vd), "bat": int, "ts": float}}

    def publish(self, uav_id, pos, vel=(0.0, 0.0, 0.0), bat=100, yaw=0.0, healthy=True):
        with self._lock:
            self._state[uav_id] = {
                "pos": pos,
                "vel": vel,
                "bat": bat,
                "yaw": yaw,
                "healthy": healthy,
                "ts": time.time(),
            }

    def snapshot(self):
        with self._lock:
            return {k: dict(v) for k, v in self._state.items()}

    def get_peers(self, uav_id):
        with self._lock:
            return {k: dict(v) for k, v in self._state.items() if k != uav_id and v.get("healthy", True)}


def apply_separation(my_pos, target, peers, min_dist=MIN_SEPARATION_M):
    """Artificial Potential Field repulsion: keeps >= min_dist from all peer UAVs."""
    adj_n, adj_e, adj_d = target
    nearest = float("inf")
    for peer in peers.values():
        pn, pe, pd = peer["pos"]
        dn, de, dd = my_pos[0] - pn, my_pos[1] - pe, my_pos[2] - pd
        dist = math.sqrt(dn * dn + de * de + dd * dd)
        nearest = min(nearest, dist)
        if 0.01 < dist < min_dist:
            push = (min_dist - dist) * 1.5
            adj_n += (dn / dist) * push
            adj_e += (de / dist) * push
    return (adj_n, adj_e, adj_d), nearest


# --- 3. PX4 Offboard MAVLink Helpers ---
def send_gcs_heartbeat(master):
    master.mav.heartbeat_send(
        mavutil.mavlink.MAV_TYPE_GCS,
        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
        0, 0, 0,
    )


def send_setpoint(master, n, e, d, yaw=0.0):
    send_gcs_heartbeat(master)
    master.mav.set_position_target_local_ned_send(
        0,
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        0b0000101111111000,
        n, e, d,
        0, 0, 0,
        0, 0, 0,
        yaw, 0,
    )


def send_pos_vel_setpoint(master, pos, vel_ff, yaw=0.0):
    """Send combined position + velocity feedforward setpoint in LOCAL_NED."""
    send_gcs_heartbeat(master)
    master.mav.set_position_target_local_ned_send(
        0,
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        0b0000101111000000,
        float(pos[0]), float(pos[1]), float(pos[2]),
        float(vel_ff[0]), float(vel_ff[1]), float(vel_ff[2]),
        0, 0, 0,
        float(yaw), 0,
    )


def poll_telemetry(master, pos, vel, bat):
    """Non-blocking read of LOCAL_POSITION_NED and SYS_STATUS telemetry."""
    for _ in range(5):
        msg = master.recv_match(type=["LOCAL_POSITION_NED", "SYS_STATUS"], blocking=False)
        if not msg:
            break
        mtype = msg.get_type()
        if mtype == "LOCAL_POSITION_NED":
            pos = (msg.x, msg.y, msg.z)
            vel = (msg.vx, msg.vy, msg.vz)
        elif mtype == "SYS_STATUS" and msg.battery_remaining >= 0:
            bat = msg.battery_remaining
    return pos, vel, bat


def main():
    bus = TelemetryBus()
    # Virtual GCS reference beacon at home (0, 0, 0) for single-UAV telemetry RX demo
    bus.publish("GCS-HOME", pos=(0.0, 0.0, 0.0), bat=100)

    waypoints = smooth_path(astar(START, GOAL))
    print(f"[PLANNER] Single-UAV Route: {waypoints}")

    master = mavutil.mavlink_connection("udpin:127.0.0.1:14540")
    master.wait_heartbeat()
    print(f"[MAVLINK] Connected (sys {master.target_system})")

    for _ in range(30):
        send_setpoint(master, float(START[0]), float(START[1]), -ALTITUDE_M)
        time.sleep(0.05)

    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0, 1, 6, 0, 0, 0, 0, 0,
    )
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0,
    )

    pos, vel, bat = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 100
    last_log = 0.0
    for idx, (wn, we) in enumerate(waypoints):
        target = (float(wn), float(we), -ALTITUDE_M)
        yaw = math.atan2(we - pos[1], wn - pos[0]) if idx > 0 else 0.0
        while True:
            pos, vel, bat = poll_telemetry(master, pos, vel, bat)
            bus.publish("DRONE-1", pos, vel, bat)
            peers = bus.get_peers("DRONE-1")
            safe_target, nearest = apply_separation(pos, target, peers, min_dist=2.0)
            send_setpoint(master, safe_target[0], safe_target[1], safe_target[2], yaw)

            if time.time() - last_log > 2.0:
                spd = math.sqrt(vel[0] ** 2 + vel[1] ** 2 + vel[2] ** 2)
                print(f"[TLM TX/RX] DRONE-1 pos=({pos[0]:.1f},{pos[1]:.1f},{-pos[2]:.1f}m) spd={spd:.1f}m/s bat={bat}% | dist_to_GCS={nearest:.1f}m")
                last_log = time.time()

            if math.sqrt((pos[0] - target[0]) ** 2 + (pos[1] - target[1]) ** 2 + (pos[2] - target[2]) ** 2) < 0.8:
                print(f"[NAV] Reached WP {idx + 1}/{len(waypoints)}")
                break
            time.sleep(0.05)

    for _ in range(40):
        send_setpoint(master, float(GOAL[0]), float(GOAL[1]), -ALTITUDE_M)
        time.sleep(0.05)
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0,
    )
    print("[PX4] Single-UAV mission complete!")


if __name__ == "__main__":
    main()

# Baseline: Empirical Noise Yield [spec: 4f3b-enyc6fe5]⁠​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌​​​​‌​‌‌‌​​‌‌​‌‌​​‌​​​‌‌​‌​​‌​‌‌​‌‌​‌​‌‌​​​​‌​‌‌​‌‌‌​​‌‌‌‌‌​​​‌‌‌​​​​​‌‌‌‌​​​​​‌‌​‌​​​​‌​‌‌​‌​‌‌‌​​‌‌​‌‌‌​‌‌‌​‌‌​​​​‌​‌‌‌​​‌​​‌‌​‌‌​‌​​‌​‌‌​‌​‌‌​​​​‌​‌‌‌​‌​‌​‌‌‌​‌​​​‌‌​‌‌‌‌​‌‌​‌‌‌​​‌‌​‌‌‌‌​‌‌​‌‌​‌​‌‌‌‌​​‌​‌‌‌‌‌​​​​‌‌​‌​​​‌‌​​‌‌​​​‌‌​​‌‌​‌‌​​​‌​​‌‌​​​‌‌​​‌‌​‌‌​​‌‌​​‌‌​​‌‌​​‌​‌​​‌‌​‌​‌​​‌‌​​‌​⁠
