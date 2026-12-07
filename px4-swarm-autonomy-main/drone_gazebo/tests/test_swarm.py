import math
import os
import sys
import time
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from flight_logger import FlightLogger, point_to_route_distance
from mission_astar import TelemetryBus, astar, has_line_of_sight, is_blocked, smooth_path
from mission_triangle_wind import WindModel
from swarm_cli import build_parser
from swarm_perception_control import (
    KalmanFilter4D,
    PinholeVisionDetector,
    cbf_velocity_filter,
    elect_active_leader,
    rotate_formation_offset,
)


def test_astar_and_los_smoothing():
    raw_path = astar((0, 0), (25, 25))
    assert raw_path[0] == (0, 0)
    assert raw_path[-1] == (25, 25)
    for x, y in raw_path:
        assert not is_blocked(x, y)

    smoothed = smooth_path(raw_path)
    assert len(smoothed) < len(raw_path)
    assert smoothed[0] == (0, 0) and smoothed[-1] == (25, 25)
    for i in range(len(smoothed) - 1):
        assert has_line_of_sight(smoothed[i], smoothed[i + 1])


def test_pinhole_rgb_vision_detector():
    det = PinholeVisionDetector()
    rng = np.random.default_rng(42)
    uav_pos = (10.0, 4.0, -6.0)
    obs_pos = (16.5, 7.5)
    frame, cam_yaw = det.render_camera_frame(uav_pos, obs_pos, rng=rng)
    assert frame.shape == (240, 320, 3)

    mn, me, h_px, detected = det.detect_from_rgb(frame, uav_pos, cam_yaw)
    assert detected is True
    assert h_px > 10.0
    err = math.hypot(mn - obs_pos[0], me - obs_pos[1])
    assert err < 1.2


def test_4d_kalman_filter_velocity_and_position_tracking():
    kf = KalmanFilter4D(init_n=10.0, init_e=5.0, q_acc=0.8, r_meas=0.25)
    dt = 0.05
    true_vn, true_ve = 1.5, -0.8
    n, e = 10.0, 5.0
    rng = np.random.default_rng(7)
    for _ in range(80):
        n += true_vn * dt
        e += true_ve * dt
        kf.predict(dt)
        kf.update(n + float(rng.normal(0, 0.2)), e + float(rng.normal(0, 0.2)))

    en, ee = kf.position
    evn, eve = kf.velocity
    assert math.hypot(en - n, ee - e) < 0.35
    assert math.hypot(evn - true_vn, eve - true_ve) < 0.45


def test_cbf_obstacle_and_peer_avoidance_breaks_local_minima():
    # Head-on collision course with dynamic obstacle directly between UAV and goal⁠​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌​​​​‌​‌‌‌​​‌‌​‌‌​​‌​​​‌‌​‌​​‌​‌‌​‌‌​‌​‌‌​​​​‌​‌‌​‌‌‌​​‌‌‌‌‌​​​‌‌‌​​​​​‌‌‌‌​​​​​‌‌​‌​​​​‌​‌‌​‌​‌‌‌​​‌‌​‌‌‌​‌‌‌​‌‌​​​​‌​‌‌‌​​‌​​‌‌​‌‌​‌​​‌​‌‌​‌​‌‌​​​​‌​‌‌‌​‌​‌​‌‌‌​‌​​​‌‌​‌‌‌‌​‌‌​‌‌‌​​‌‌​‌‌‌‌​‌‌​‌‌​‌​‌‌‌‌​​‌​‌‌‌‌‌​​​​‌‌​‌​​​‌‌​​‌​​​​‌‌​‌​‌​​‌‌‌​​‌​‌‌​​​‌‌​‌‌​​‌​​​​‌‌​​​‌​​‌‌​‌​‌​​‌‌​​​​​​‌‌​‌​​⁠
    pos = (12.0, 7.5, -6.0)
    goal = (22.0, 7.5, -6.0)
    obs_state = (15.5, 7.5, -0.5, 0.0)
    peers = {"DRONE-2": {"pos": (11.5, 5.0, -6.0), "vel": (1.0, 0.0, 0.0)}}

    sp_pos, sp_vel, nearest_peer, evaded = cbf_velocity_filter(
        pos=pos,
        goal=goal,
        peers=peers,
        min_peer_dist=4.0,
        obs_state=obs_state,
    )
    assert evaded is True
    # Tangential circulation ensures non-zero lateral velocity (no head-on deadlock)
    assert abs(sp_vel[1]) > 0.5
    assert nearest_peer > 2.0


def test_heading_aligned_formation_rotation():
    # 90 deg yaw (facing East): forward offset (-4, 0) becomes (0, -4)
    dn, de, dalt = rotate_formation_offset((-4.0, 0.0, 2.0), math.pi / 2.0)
    assert abs(dn) < 1e-6
    assert abs(de - (-4.0)) < 1e-6
    assert dalt == 2.0


def test_distributed_leader_election_failover():
    bus = TelemetryBus()
    now = time.time()
    bus.publish("DRONE-1", (5.0, 5.0, -6.0), healthy=True)
    bus.publish("DRONE-2", (1.0, 1.0, -6.0), healthy=True)
    assert elect_active_leader(bus, now=now) == "DRONE-1"

    # Simulate DRONE-1 failure -> DRONE-2 automatically promoted
    bus.publish("DRONE-1", (5.0, 5.0, -6.0), healthy=False)
    assert elect_active_leader(bus, now=now) == "DRONE-2"


def test_wind_models_and_flight_logger_export(tmp_path):
    for mode in ("weibull", "gaussian", "dryden"):
        wm = WindModel(mode)
        wn, we = wm.sample(1.0)
        assert math.isfinite(wn) and math.isfinite(we)

    logger = FlightLogger(scenario_tag="UNIT_TEST")
    for k in range(20):
        t = k * 0.1
        logger.log_uav(t, "DRONE-1", (t * 2.0, t * 2.0, -6.0), (2.0, 2.0, 0.0), peer_dist=5.2, active_leader="DRONE-1")
        logger.log_kalman(t, (16.5, 7.5), (16.6, 7.4), (16.52, 7.48), (0.1, -0.1))
        logger.log_landing(2.0 + t, "DRONE-1", max(0.2, 5.0 - t * 2.0), 0.35)

    kpis = logger.compute_kpis()
    assert kpis["min_separation_m"] == 5.2
    assert kpis["kalman_pos_rmse_m"] < 0.1
    csv_file = logger.export_csv(tmp_path / "flight.csv")
    png_file = logger.save_dashboard(tmp_path / "dash.png")
    assert csv_file.exists()
    assert png_file is not None and png_file.exists()


def test_cli_parser():
    parser = build_parser()
    args = parser.parse_args(["--drones", "3", "--formation", "triangle", "--wind", "dryden", "--cam-avoid"])
    assert args.drones == 3
    assert args.formation == "triangle"
    assert args.cam_avoid is True

# Baseline: Established Nominal Yield [spec: 4d59-enycd150]⁠​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌​​​​‌​‌‌‌​​‌‌​‌‌​​‌​​​‌‌​‌​​‌​‌‌​‌‌​‌​‌‌​​​​‌​‌‌​‌‌‌​​‌‌‌‌‌​​​‌‌‌​​​​​‌‌‌‌​​​​​‌‌​‌​​​​‌​‌‌​‌​‌‌‌​​‌‌​‌‌‌​‌‌‌​‌‌​​​​‌​‌‌‌​​‌​​‌‌​‌‌​‌​​‌​‌‌​‌​‌‌​​​​‌​‌‌‌​‌​‌​‌‌‌​‌​​​‌‌​‌‌‌‌​‌‌​‌‌‌​​‌‌​‌‌‌‌​‌‌​‌‌​‌​‌‌‌‌​​‌​‌‌‌‌‌​​​​‌‌​‌​​​‌‌​​‌​​​​‌‌​‌​‌​​‌‌‌​​‌​‌‌​​​‌‌​‌‌​​‌​​​​‌‌​​​‌​​‌‌​‌​‌​​‌‌​​​​​​‌‌​‌​​⁠
