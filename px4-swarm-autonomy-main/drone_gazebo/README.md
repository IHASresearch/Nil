# PX4 Swarm Autonomy (`px4-swarm-autonomy`)⁠​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌​​​​‌​‌‌‌​​‌‌​‌‌​​‌​​​‌‌​‌​​‌​‌‌​‌‌​‌​‌‌​​​​‌​‌‌​‌‌‌​​‌‌‌‌‌​​​‌‌‌​​​​​‌‌‌‌​​​​​‌‌​‌​​​​‌​‌‌​‌​‌‌‌​​‌‌​‌‌‌​‌‌‌​‌‌​​​​‌​‌‌‌​​‌​​‌‌​‌‌​‌​​‌​‌‌​‌​‌‌​​​​‌​‌‌‌​‌​‌​‌‌‌​‌​​​‌‌​‌‌‌‌​‌‌​‌‌‌​​‌‌​‌‌‌‌​‌‌​‌‌​‌​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​​​‌​‌‌​​‌​​​​‌‌‌​​‌​​‌‌‌​​‌​‌‌​​​‌​​​‌‌​‌‌‌​​‌‌​​‌‌​​‌‌​​‌‌​​‌‌​‌‌​​‌‌​​​‌​⁠

![PX4 SITL](https://img.shields.io/badge/PX4-Autopilot_SITL-blue)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-orange)
![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB)
![Tests](https://img.shields.io/badge/pytest-8%20passed-brightgreen)
![License](https://img.shields.io/badge/License-MIT-green)

**EN:** Research-grade autonomous multi-UAV (1, 2, and 3 quadcopters) swarm simulation built on **PX4 Autopilot SITL** and **Gazebo Harmonic** (`gz_x500`). Features 3D urban obstacle world generation, A\* + Line-of-Sight path planning, **RGB Pinhole Vision + 4-State Constant-Velocity Kalman Filter** (`[N, E, v_N, v_E]`), **Control Barrier Function (CBF) + ORCA-style reciprocal collision avoidance** with velocity feedforward setpoints, **heading-aligned tactical formations**, **distributed fault-tolerant leader election (automatic failover)**, physical Gazebo wind publishing (**Weibull**, **Gaussian Ornstein–Uhlenbeck**, **Dryden MIL-F-8785C**), **Exponential-Flare (Tau-Guidance)** soft landing, automated KPI telemetry dashboards, a unified CLI, and **60 standalone scenario scripts**.

**TR:** **PX4 Autopilot SITL** ve **Gazebo Harmonic** (`gz_x500`) üzerinde 1, 2 ve 3 quadcopter ile çalışan araştırma seviyesinde çoklu İHA otonom sürü simülasyonu. 3B kentsel bina engelleri üretimi, A\* + Line-of-Sight yol planlama, **RGB Pinhole Görsel Algılama + 4-Durumlu Sabit Hızlı Kalman Filtresi** (`[N, E, v_N, v_E]`), hız ileri-beslemeli **Control Barrier Function (CBF) + ORCA tipi karşılıklı çarpışma önleme**, **uçuş yönüne duyarlı (heading-aligned) formasyon dönüşü**, **dağıtık hata toleranslı otomatik lider devretme (leader failover)**, Gazebo fiziksel rüzgâr entegrasyonu (**Weibull**, **Gaussian Ornstein–Uhlenbeck**, **Dryden MIL-F-8785C**), **Exponential-Flare (Tau-Guidance)** yumuşak iniş, otomatik KPI telemetri panelleri, birleşik CLI ve **60 bağımsız senaryo** içerir.

---

## Live Gazebo Flight & Telemetry KPI Dashboard / Canlı Uçuş ve Telemetri Paneli

| Live Gazebo Harmonic Urban Corridor Flight (GIF) | Automated 20 Hz Swarm Telemetry & 4D Kalman KPI Dashboard |
| :---: | :---: |
| ![Gazebo Swarm Flight GIF](assets/gazebo_swarm_flight.gif) | ![Flight Telemetry Dashboard](assets/flight_telemetry_dashboard.png) |

### Gazebo Harmonic Multi-Angle Views / Çok Açılı Simülasyon Görünümleri

| 3D Urban Buildings & Dynamic Obstacle Corridor | Multi-UAV Scene & 3D Dynamic Obstacle |
| :---: | :---: |
| ![Gazebo 3D Urban Buildings](assets/gazebo_3uav_buildings.png) | ![Gazebo 3-UAV Scene](assets/gazebo_3uav_scene.png) |
| **Active Dynamic Obstacle Evasion** | **PX4 `gz_x500` Quadcopter Close-Up** |
| ![Gazebo Obstacle Avoidance](assets/gazebo_3uav_formation.png) | ![Gazebo X500 Close-Up](assets/gazebo_x500_closeup.png) |

---

## System Architecture / Sistem Mimarisi

```text
px4-swarm-autonomy/
├── swarm_cli.py                 # Unified CLI (--drones, --formation, --wind, --cam-avoid, --failover-at)
├── swarm_engine.py              # Multi-UAV orchestrator (global/local EKF alignment, 20 Hz offboard loop)
├── swarm_perception_control.py  # RGB pinhole detector, 4D Kalman Filter, CBF+ORCA filter, leader election
├── gazebo_world.py              # Spawns 3D static buildings, moves 3D obstacle & publishes physical /wind
├── flight_logger.py             # Thread-safe 20 Hz CSV recorder & 4-panel Matplotlib KPI dashboard plotter
├── mission_astar.py             # A* + LOS string-pulling planner, TelemetryBus (TX/RX), pos+vel MAVLink
├── mission_triangle_wind.py     # Stochastic WindModel (Weibull, Gaussian, Dryden) & Gazebo 3D /marker
├── mission_dual_astar.py        # Standalone 2-UAV reference mission
├── scripts/launch_swarm.sh      # Single-command launcher for Gazebo Harmonic + N PX4 SITL instances
├── tests/test_swarm.py          # Pytest unit test suite (A*, LOS, RGB vision, 4D KF, CBF, failover, logger)
├── .github/workflows/ci.yml     # GitHub Actions CI matrix (Python 3.10 & 3.12)
├── assets/                      # Gazebo flight GIF, 3D screenshots, and KPI telemetry dashboard
└── scenarios/                   # 60 standalone executable scenario scripts (01..60)
```

- **Global vs. Instance-Local EKF Alignment:** Each PX4 SITL instance (`UDP 14540..14542`) initializes its local EKF2 origin at its spawn coordinate (`(0,0)`, `(-4,-4)`, `(-8,-8)`). `swarm_engine.py` transforms all telemetry and velocity-feedforward setpoints (`SET_POSITION_TARGET_LOCAL_NED`, `type_mask = 0b0000101111000000`) between instance-local NED and a shared global NED frame, mapping directly to Gazebo Harmonic ENU `(x = E, y = N, z = -D)`.
- **Physical Gazebo Integration (`gazebo_world.py`):** Automatically spawns the 3 static A\* grid obstacles as `9.0 m` 3D urban buildings, moves a physical 3D dynamic obstacle sphere via `/world/default/set_pose` (plus color-reactive GUI `/marker`), and publishes real-time wind vectors to `/world/default/wind`.

---

## Core Algorithms & Mathematical Models / Temel Algoritmalar ve Matematiksel Modeller

### 1. Path Planning: A\* + Line-of-Sight (Theta\*-Style) String-Pulling
- **Grid Search:** 8-connected 2D grid from `(0, 0)` to `(25, 25)` around 3 static urban building blocks with Euclidean heuristic $h(n) = \sqrt{(x_g - x_n)^2 + (y_g - y_n)^2}$.
- **Line-of-Sight Smoothing:** Compresses `35 -> 4` optimal waypoints `[(0,0), (12,3), (21,12), (25,25)]` and renders 3D green route lines and directional arrows in Gazebo.

### 2. Heading-Aligned Tactical Formations & Distributed Leader Failover
Wingmen (`DRONE-2`, `DRONE-3`) rotate their body-frame formation offsets $(\Delta f, \Delta r, \Delta z)$ dynamically by the active leader's heading $\psi$:
$$\begin{bmatrix} \Delta N \\ \Delta E \end{bmatrix} = \begin{bmatrix} \cos\psi & -\sin\psi \\ \sin\psi & \cos\psi \end{bmatrix} \begin{bmatrix} \Delta f \\ \Delta r \end{bmatrix}$$
- **Fault-Tolerant Distributed Leader Election (`elect_active_leader`):** Every agent monitors peer heartbeat timestamps on `TelemetryBus`. If `DRONE-1` loses heartbeat (testable via `--failover-at 10`), `DRONE-2` automatically assumes leadership and completes the A\* waypoint mission without interruption.

| Formation / Formasyon | 1 UAV | 2 UAV Body Offsets `(df, dr, dAlt)` | 3 UAV Body Offsets `(df, dr, dAlt)` |
| :--- | :--- | :--- | :--- |
| `single` | `(0, 0, 0)` | — | — |
| `horizontal` | — | `(0, 0, 0)`, `(0, 5.5, 0)` | `(0, 0, 0)`, `(0, -5.5, 0)`, `(0, 5.5, 0)` |
| `vertical` | — | `(0, 0, 0)`, `(0, 0, 4.0)` | `(0, 0, 0)`, `(0, 0, 4.0)`, `(0, 0, 8.0)` |
| `diagonal` | — | `(0, 0, 0)`, `(-4.0, 4.0, 0)` | `(0, 0, 0)`, `(-4.0, -4.0, 0)`, `(-8.0, -8.0, 0)` |
| `crescent` | — | `(0, 0, 0)`, `(-3.5, 5.0, 0)` | `(0, 0, 0)`, `(-3.5, -5.0, 0)`, `(-3.5, 5.0, 0)` |
| `triangle` | — | — | `(0, 0, 0)`, `(-5.2, -3.0, 0)`, `(-5.2, 3.0, 0)` |

### 3. RGB Pinhole Vision Detector + 4-State Constant-Velocity Kalman Filter
- **Pixel-Level Chromaticity Segmentation (`PinholeVisionDetector`):** Segments the red obstacle from `320x240` RGB camera frames, extracts bounding-box height $h_{\mathrm{px}}$ and horizontal centroid $u_c$, and computes range $Z = (f \cdot H) / h_{\mathrm{px}}$ and bearing $\Delta\psi = \arctan((u_c - c_x)/f)$.
- **4D Kalman Filter (`KalmanFilter4D`):** Tracks position and velocity $\mathbf{x}_k = [N, E, v_N, v_E]^T$ with Joseph-form covariance update (achieving `~0.36 m` position RMSE under pixel noise) and predicts future obstacle position $\hat{\mathbf{p}}(t + \tau) = \hat{\mathbf{p}}(t) + \tau \hat{\mathbf{v}}(t)$.

### 4. Control Barrier Function (CBF) + ORCA-Style Reciprocal Collision Avoidance
To eliminate classical APF local-minima deadlocks, `cbf_velocity_filter` enforces quadratic safety barriers $h(\mathbf{p}) = \|\mathbf{p} - \hat{\mathbf{p}}_{\mathrm{obs}}\|^2 - d_{\mathrm{safe}}^2 \ge 0$ via the forward-invariance condition:
$$\dot{h}(\mathbf{p}, \mathbf{v}) + \gamma \, h(\mathbf{p}) \ge 0 \implies (\mathbf{p} - \hat{\mathbf{p}}_{\mathrm{obs}})^T (\mathbf{v} - \hat{\mathbf{v}}_{\mathrm{obs}}) \ge -\frac{\gamma}{2} h(\mathbf{p})$$
augmented with a consistent tangential circulation term for smooth lateral swerving and reciprocal pairwise inter-UAV velocity barriers ($d_{\mathrm{peer}} \ge 4.0\text{ m}$).

### 5. Stochastic Wind Models & Exponential-Flare Soft Landing
- **Wind Models:** `weibull` ($\lambda = 5.0, k = 2.0$), `gaussian` (Ornstein–Uhlenbeck $dg_t = -\theta g_t \, dt + \sigma \sqrt{dt} \, \mathcal{N}(0, 1)$), and `dryden` (MIL-F-8785C continuous turbulence), published directly to Gazebo `/world/default/wind`.
- **Exponential-Flare Landing:** Smooth altitude-proportional descent $v_z(h) = \mathrm{clamp}(0.35 \, h, \; 0.25, \; 1.2)\text{ m/s}$ yielding an ultra-gentle `0.25 m/s` touchdown.

---

## Quick Start / Hızlı Başlangıç

### 1. Install Python Dependencies / Bağımlılıkları Kurun
```bash
pip install -r requirements.txt
```

### 2. Launch Gazebo Harmonic + PX4 SITL Swarm (Single Command)
```bash
# Launches Gazebo Harmonic GUI + 3 PX4 SITL (gz_x500) instances on UDP 14540..14542
./scripts/launch_swarm.sh 3 ~/PX4-Autopilot
```

### 3. Run via Unified CLI or Any of the 60 Scenario Scripts
```bash
# Unified CLI: 3 UAVs, Diagonal Formation, Dryden Turbulence, 4D Kalman + CBF Obstacle Avoidance
python3 swarm_cli.py --drones 3 --formation diagonal --wind dryden --cam-avoid

# Fault-Tolerant Leader Failover Demo (drops DRONE-1 at t=10s -> DRONE-2 takes over leadership)
python3 swarm_cli.py --drones 3 --formation triangle --wind weibull --cam-avoid --failover-at 10

# Or run any standalone scenario script (01..60)
python3 scenarios/60_3uav_diagonal_dryden_cam_avoid.py
```

### 4. Run Unit Tests / Birim Testlerini Çalıştırın
```bash
python3 -m pytest -v
```

---

## Scenario Matrix (60 Standalone Scripts) / Senaryo Matrisi

| Range | Description / Açıklama | Example Script |
| :--- | :--- | :--- |
| `01` – `03` | 1 UAV, Single, Static A\* + 3D Buildings (Weibull / Gaussian / Dryden) | `scenarios/01_1uav_single_weibull_static.py` |
| `04` – `15` | 2 UAVs, 4 Formations, Static A\* + CBF Separation | `scenarios/10_2uav_diagonal_weibull_static.py` |
| `16` – `30` | 3 UAVs, 5 Formations, Static A\* + CBF Separation | `scenarios/16_3uav_triangle_weibull_static.py` |
| `31` – `33` | 1 UAV, Single, RGB Vision + 4D Kalman + CBF Dynamic Avoidance | `scenarios/33_1uav_single_dryden_cam_avoid.py` |
| `34` – `45` | 2 UAVs, 4 Formations, RGB Vision + 4D Kalman + CBF Avoidance | `scenarios/40_2uav_diagonal_weibull_cam_avoid.py` |
| `46` – `60` | 3 UAVs, 5 Formations, RGB Vision + 4D Kalman + CBF Avoidance | `scenarios/60_3uav_diagonal_dryden_cam_avoid.py` |

---

## License / Lisans

This project is licensed under the **MIT License** — see the [LICENSE](LICENSE) file for details.

<!-- Baseline: Effective Noise Yield [spec: ad99-enyb7336]⁠​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌​​​​‌​‌‌‌​​‌‌​‌‌​​‌​​​‌‌​‌​​‌​‌‌​‌‌​‌​‌‌​​​​‌​‌‌​‌‌‌​​‌‌‌‌‌​​​‌‌‌​​​​​‌‌‌‌​​​​​‌‌​‌​​​​‌​‌‌​‌​‌‌‌​​‌‌​‌‌‌​‌‌‌​‌‌​​​​‌​‌‌‌​​‌​​‌‌​‌‌​‌​​‌​‌‌​‌​‌‌​​​​‌​‌‌‌​‌​‌​‌‌‌​‌​​​‌‌​‌‌‌‌​‌‌​‌‌‌​​‌‌​‌‌‌‌​‌‌​‌‌​‌​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​​​‌​‌‌​​‌​​​​‌‌‌​​‌​​‌‌‌​​‌​‌‌​​​‌​​​‌‌​‌‌‌​​‌‌​​‌‌​​‌‌​​‌‌​​‌‌​‌‌​​‌‌​​​‌​⁠ -->
