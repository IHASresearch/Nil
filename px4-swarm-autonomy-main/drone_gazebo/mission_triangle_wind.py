import argparse
import math
import random
import subprocess
import threading
import time
from pymavlink import mavutil
from mission_astar import (
    MIN_SEPARATION_M,
    TelemetryBus,
    apply_separation,
    astar,
    poll_telemetry,
    send_setpoint,
    smooth_path,
)


def _gz_marker(req_str):
    subprocess.Popen(
        ["gz", "service", "-s", "/marker", "--reqtype", "gz.msgs.Marker", "--reptype", "gz.msgs.Empty", "--timeout", "500", "--req", req_str],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )


def draw_route_and_arrows(waypoints, alt_m):
    """⁠​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌​​​​‌​‌‌‌​​‌‌​‌‌​​‌​​​‌‌​‌​​‌​‌‌​‌‌​‌​‌‌​​​​‌​‌‌​‌‌‌​​‌‌‌‌‌​​​‌‌‌​​​​​‌‌‌‌​​​​​‌‌​‌​​​​‌​‌‌​‌​‌‌‌​​‌‌​‌‌‌​‌‌‌​‌‌​​​​‌​‌‌‌​​‌​​‌‌​‌‌​‌​​‌​‌‌​‌​‌‌​​​​‌​‌‌‌​‌​‌​‌‌‌​‌​​​‌‌​‌‌‌‌​‌‌​‌‌‌​​‌‌​‌‌‌‌​‌‌​‌‌​‌​‌‌‌‌​​‌​‌‌‌‌‌​​​​‌‌​​‌​​​‌‌​​‌​​​‌‌​​​​​​‌‌‌​​‌​​‌‌​‌​‌​‌‌​​‌​​​​‌‌​‌‌​​​‌‌​​‌​​​‌‌‌​​‌​​‌‌​‌‌​⁠Draw 3D green route line + red direction arrows in Gazebo (NED -> Gazebo ENU: x=E, y=N, z=alt)."""
    pts = " ".join(f"point: {{x: {e}, y: {n}, z: {alt_m}}}" for n, e in waypoints)
    _gz_marker(
        f'ns: "route" id: 100 action: ADD_MODIFY type: LINE_STRIP '
        f'material: {{ambient: {{r: 0, g: 1, b: 0, a: 1}} diffuse: {{r: 0, g: 1, b: 0, a: 1}}}} {pts}'
    )
    for i in range(len(waypoints) - 1):
        n1, e1 = waypoints[i]
        n2, e2 = waypoints[i + 1]
        mn, me = (n1 + n2) / 2.0, (e1 + e2) / 2.0
        dx, dy = e2 - e1, n2 - n1
        length = math.hypot(dx, dy) or 1.0
        ux, uy = dx / length, dy / length
        # Arrowhead wing tips (V-shape arrow pointing in travel direction)
        tip_x, tip_y = me + ux * 1.5, mn + uy * 1.5
        left_x, left_y = me - uy * 0.9, mn + ux * 0.9
        right_x, right_y = me + uy * 0.9, mn - ux * 0.9
        _gz_marker(
            f'ns: "route" id: {110 + i} action: ADD_MODIFY type: LINE_LIST '
            f'material: {{ambient: {{r: 1, g: 0.1, b: 0.1, a: 1}} diffuse: {{r: 1, g: 0.1, b: 0.1, a: 1}}}} '
            f'point: {{x: {me - ux * 1.5}, y: {mn - uy * 1.5}, z: {alt_m}}} point: {{x: {tip_x}, y: {tip_y}, z: {alt_m}}} '
            f'point: {{x: {tip_x}, y: {tip_y}, z: {alt_m}}} point: {{x: {left_x}, y: {left_y}, z: {alt_m}}} '
            f'point: {{x: {tip_x}, y: {tip_y}, z: {alt_m}}} point: {{x: {right_x}, y: {right_y}, z: {alt_m}}}'
        )


def update_heading_arrow(pos, target):
    """Update live cyan direction arrow ahead of Leader (NED -> Gazebo ENU: x=E, y=N, z=alt)."""
    x1, y1, z1 = pos[1], pos[0], -pos[2]
    dx, dy = target[1] - pos[1], target[0] - pos[0]
    length = math.hypot(dx, dy) or 1.0
    ux, uy = dx / length, dy / length
    x2, y2 = x1 + ux * 4.0, y1 + uy * 4.0
    lx, ly = x2 - ux * 1.0 - uy * 0.6, y2 - uy * 1.0 + ux * 0.6
    rx, ry = x2 - ux * 1.0 + uy * 0.6, y2 - uy * 1.0 - ux * 0.6
    _gz_marker(
        f'ns: "heading" id: 200 action: ADD_MODIFY type: LINE_LIST '
        f'material: {{ambient: {{r: 0, g: 0.8, b: 1, a: 1}} diffuse: {{r: 0, g: 0.8, b: 1, a: 1}}}} '
        f'point: {{x: {x1}, y: {y1}, z: {z1}}} point: {{x: {x2}, y: {y2}, z: {z1}}} '
        f'point: {{x: {x2}, y: {y2}, z: {z1}}} point: {{x: {lx}, y: {ly}, z: {z1}}} '
        f'point: {{x: {x2}, y: {y2}, z: {z1}}} point: {{x: {rx}, y: {ry}, z: {z1}}}'
    )

ALTITUDE_M = 6.0
# Formation offsets: (dNorth, dEast, dAltitude) relative to DRONE-1 Leader
FORMATIONS = {
    "triangle": {
        "DRONE-1": (0.0, 0.0, 0.0),
        "DRONE-2": (-5.2, -3.0, 0.0),
        "DRONE-3": (-5.2, 3.0, 0.0),
    },
    "crescent": {  # Yarı hilal (geniş yay)
        "DRONE-1": (0.0, 0.0, 0.0),
        "DRONE-2": (-3.5, -5.0, 0.0),
        "DRONE-3": (-3.5, 5.0, 0.0),
    },
    "vertical": {  # Dikey (üst üste 4 m aralık)
        "DRONE-1": (0.0, 0.0, 0.0),
        "DRONE-2": (0.0, 0.0, 4.0),
        "DRONE-3": (0.0, 0.0, 8.0),
    },
    "horizontal": {  # Yatay (yan yana 5.5 m aralık)
        "DRONE-1": (0.0, 0.0, 0.0),
        "DRONE-2": (0.0, -5.5, 0.0),
        "DRONE-3": (0.0, 5.5, 0.0),
    },
}


class WindModel:
    """Selectable wind models: weibull, gaussian (Ornstein-Uhlenbeck), dryden (MIL-F-8785C), sinusoidal."""

    def __init__(self, mode="weibull"):
        self.mode = mode
        self.gust_n = 0.0
        self.gust_e = 0.0
        self.angle = math.radians(55.0)
        self.speed = 4.5
        self._last_t = 0.0

    def sample(self, t):
        dt = max(0.02, min(0.5, t - self._last_t))
        self._last_t = t

        if self.mode == "weibull":
            if random.random() < 0.25:
                self.speed = min(10.0, random.weibullvariate(5.0, 2.0))
            self.angle += random.gauss(0.0, 0.04)
            return self.speed * math.cos(self.angle), self.speed * math.sin(self.angle)

        if self.mode == "gaussian":
            theta, sigma = 1.2, 2.0
            self.gust_n += -theta * self.gust_n * dt + sigma * math.sqrt(dt) * random.gauss(0, 1)
            self.gust_e += -theta * self.gust_e * dt + sigma * math.sqrt(dt) * random.gauss(0, 1)
            return 2.5 + self.gust_n, 3.8 + self.gust_e

        if self.mode == "dryden":
            tau = 15.0 / 5.0
            a = math.exp(-dt / tau)
            s = 1.8 * math.sqrt(max(0.0, 1.0 - a * a))
            self.gust_n = a * self.gust_n + s * random.gauss(0, 1)
            self.gust_e = a * self.gust_e + s * random.gauss(0, 1)
            return 2.5 + self.gust_n, 3.8 + self.gust_e

        return 2.5 + 1.2 * math.sin(0.7 * t), 3.8 + 1.5 * math.cos(0.5 * t)


def connect_and_arm(port, init_target):
    master = mavutil.mavlink_connection(f"udpin:127.0.0.1:{port}")
    master.wait_heartbeat()
    for _ in range(30):
        send_setpoint(master, *init_target)
        time.sleep(0.05)
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0, 1, 6, 0, 0, 0, 0, 0,
    )
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0,
    )
    return master


def run_leader(port, bus, done_event, wind_mode):
    waypoints = smooth_path(astar((0, 0), (25, 25)))
    draw_route_and_arrows(waypoints, ALTITUDE_M)
    print(f"[DRONE-1 LEADER] A*+LOS Route: {waypoints} @ {ALTITUDE_M}m | Wind: {wind_mode.upper()}")
    master = connect_and_arm(port, (0.0, 0.0, -ALTITUDE_M))
    print(f"[DRONE-1 LEADER] Connected (UDP {port}), ARMED & OFFBOARD")

    wind = WindModel(wind_mode)
    pos, vel, bat = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 100
    t0 = time.time()
    last_log = 0.0

    for idx, (wn, we) in enumerate(waypoints):
        target = (float(wn), float(we), -ALTITUDE_M)
        yaw = math.atan2(we - pos[1], wn - pos[0]) if idx > 0 else 0.0
        while True:
            t = time.time() - t0
            pos, vel, bat = poll_telemetry(master, pos, vel, bat)
            bus.publish("DRONE-1", pos, vel, bat)
            peers = bus.get_peers("DRONE-1")

            wind_n, wind_e = wind.sample(t)
            wind_target = (target[0] + 0.06 * wind_n, target[1] + 0.06 * wind_e, target[2])

            safe_target, peer_dist = apply_separation(pos, wind_target, peers, MIN_SEPARATION_M)
            send_setpoint(master, safe_target[0], safe_target[1], safe_target[2], yaw)

            if time.time() - last_log > 2.5:
                update_heading_arrow(pos, target)
                wspd = math.hypot(wind_n, wind_e)
                print(
                    f"[TLM/{wind_mode.upper()}] DRONE-1 pos=({pos[0]:.1f},{pos[1]:.1f},{-pos[2]:.1f}m) bat={bat}% "
                    f"| min_peer={peer_dist:.2f}m | wind={wspd:.1f}m/s ({wind_n:+.1f},{wind_e:+.1f})"
                )
                last_log = time.time()

            if math.sqrt((pos[0] - target[0]) ** 2 + (pos[1] - target[1]) ** 2 + (pos[2] - target[2]) ** 2) < 1.2:
                print(f"[DRONE-1 LEADER] Reached WP {idx + 1}/{len(waypoints)}")
                break
            time.sleep(0.05)

    # Hover 3s in triangle formation at Point B, then signal landing
    for _ in range(60):
        pos, vel, bat = poll_telemetry(master, pos, vel, bat)
        bus.publish("DRONE-1", pos, vel, bat)
        send_setpoint(master, 25.0, 25.0, -ALTITUDE_M)
        time.sleep(0.05)

    done_event.set()
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0,
    )
    print("[DRONE-1 LEADER] Landing at B. Done!")


def run_wingman(name, port, bus, done_event, offset, wind_mode):
    off_n, off_e, off_alt = offset
    alt = ALTITUDE_M + off_alt
    master = connect_and_arm(port, (off_n, off_e, -alt))
    print(f"[{name} WING] Connected (UDP {port}), ARMED & OFFBOARD | offset=({off_n}, {off_e}, +{off_alt}m)")

    wind = WindModel(wind_mode)
    pos, vel, bat = (off_n, off_e, 0.0), (0.0, 0.0, 0.0), 100
    t0 = time.time()
    last_log = 0.0

    while not done_event.is_set():
        t = time.time() - t0
        pos, vel, bat = poll_telemetry(master, pos, vel, bat)
        bus.publish(name, pos, vel, bat)
        peers = bus.get_peers(name)

        leader = peers.get("DRONE-1")
        if leader:
            ln, le, _ = leader["pos"]
            target = (ln + off_n, le + off_e, -alt)
        else:
            target = (off_n, off_e, -alt)

        wind_n, wind_e = wind.sample(t)
        wind_target = (target[0] + 0.06 * wind_n, target[1] + 0.06 * wind_e, target[2])

        safe_target, peer_dist = apply_separation(pos, wind_target, peers, MIN_SEPARATION_M)
        send_setpoint(master, safe_target[0], safe_target[1], safe_target[2], 0.0)

        if time.time() - last_log > 3.0:
            sep = " [SEP!]" if peer_dist < MIN_SEPARATION_M else ""
            print(
                f"[TLM/{wind_mode.upper()}] {name} pos=({pos[0]:.1f},{pos[1]:.1f},{-pos[2]:.1f}m) "
                f"bat={bat}% | min_peer={peer_dist:.2f}m{sep}"
            )
            last_log = time.time()
        time.sleep(0.05)

    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0,
    )
    print(f"[{name} WING] Landing in formation. Done!")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--formation", choices=FORMATIONS.keys(), default="triangle")
    parser.add_argument("--wind", choices=["weibull", "gaussian", "dryden", "sinusoidal"], default="weibull")
    args = parser.parse_args()
    offsets = FORMATIONS[args.formation]
    print(f"[SWARM] Formation: {args.formation.upper()} | Wind: {args.wind.upper()}")

    swarm_bus = TelemetryBus()
    done = threading.Event()
    threads = [
        threading.Thread(target=run_leader, args=(14540, swarm_bus, done, args.wind)),
        threading.Thread(target=run_wingman, args=("DRONE-2", 14541, swarm_bus, done, offsets["DRONE-2"], args.wind)),
        threading.Thread(target=run_wingman, args=("DRONE-3", 14542, swarm_bus, done, offsets["DRONE-3"], args.wind)),
    ]
    for th in threads:
        th.start()
    for th in threads:
        th.join()
    print(f"[SWARM] {args.formation.upper()} + {args.wind.upper()} wind mission complete!")

# Baseline: Established Nominal Yield [spec: 2209-eny5d629]⁠​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌​​​​‌​‌‌‌​​‌‌​‌‌​​‌​​​‌‌​‌​​‌​‌‌​‌‌​‌​‌‌​​​​‌​‌‌​‌‌‌​​‌‌‌‌‌​​​‌‌‌​​​​​‌‌‌‌​​​​​‌‌​‌​​​​‌​‌‌​‌​‌‌‌​​‌‌​‌‌‌​‌‌‌​‌‌​​​​‌​‌‌‌​​‌​​‌‌​‌‌​‌​​‌​‌‌​‌​‌‌​​​​‌​‌‌‌​‌​‌​‌‌‌​‌​​​‌‌​‌‌‌‌​‌‌​‌‌‌​​‌‌​‌‌‌‌​‌‌​‌‌​‌​‌‌‌‌​​‌​‌‌‌‌‌​​​​‌‌​​‌​​​‌‌​​‌​​​‌‌​​​​​​‌‌‌​​‌​​‌‌​‌​‌​‌‌​​‌​​​​‌‌​‌‌​​​‌‌​​‌​​​‌‌‌​​‌​​‌‌​‌‌​⁠
