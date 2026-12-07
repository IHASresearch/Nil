"""⁠​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌​​​​‌​‌‌‌​​‌‌​‌‌​​‌​​​‌‌​‌​​‌​‌‌​‌‌​‌​‌‌​​​​‌​‌‌​‌‌‌​​‌‌‌‌‌​​​‌‌‌​​​​​‌‌‌‌​​​​​‌‌​‌​​​​‌​‌‌​‌​‌‌‌​​‌‌​‌‌‌​‌‌‌​‌‌​​​​‌​‌‌‌​​‌​​‌‌​‌‌​‌​​‌​‌‌​‌​‌‌​​​​‌​‌‌‌​‌​‌​‌‌‌​‌​​​‌‌​‌‌‌‌​‌‌​‌‌‌​​‌‌​‌‌‌‌​‌‌​‌‌​‌​‌‌‌‌​​‌​‌‌‌‌‌​​​​‌‌‌​​‌​​‌‌​‌‌​​​‌‌​​​‌​‌‌​​‌​‌​​‌‌‌​​​​​‌‌​‌​​​‌‌​​​‌​​​‌‌​‌​‌​​‌‌​‌​​​​‌‌​‌​‌⁠Flight Telemetry Logger & Automated Engineering KPI Dashboard Generator."""

import csv
import math
import threading
from pathlib import Path
from mission_astar import MIN_SEPARATION_M, OBSTACLES


def point_to_route_distance(n, e, waypoints):
    """Minimum perpendicular 2D cross-track error from (n, e) to polyline waypoints."""
    best = float("inf")
    for i in range(len(waypoints) - 1):
        n1, e1 = waypoints[i]
        n2, e2 = waypoints[i + 1]
        dn, de = n2 - n1, e2 - e1
        seg_len2 = dn * dn + de * de
        if seg_len2 < 1e-9:
            best = min(best, math.hypot(n - n1, e - e1))
            continue
        u = max(0.0, min(1.0, ((n - n1) * dn + (e - e1) * de) / seg_len2))
        proj_n, proj_e = n1 + u * dn, e1 + u * de
        best = min(best, math.hypot(n - proj_n, e - proj_e))
    return best


class FlightLogger:
    """Thread-safe 20 Hz swarm telemetry recorder, KPI calculator, and Matplotlib dashboard plotter."""

    def __init__(self, scenario_tag="swarm", waypoints=None):
        self.scenario_tag = scenario_tag
        self.waypoints = waypoints or [(0, 0), (12, 3), (21, 12), (25, 25)]
        self._lock = threading.Lock()
        self.uav_samples = {}  # {name: [(t, n, e, alt, vn, ve, vz), ...]}
        self.sep_samples = []  # [(t, min_dist)]
        self.kf_samples = []   # [(t, true_n, true_e, meas_n, meas_e, est_n, est_e, est_vn, est_ve)]
        self.landing_samples = {}  # {name: [(t, alt, vz_cmd)]}
        self.leader_events = []  # [(t, leader_name)]

    def log_uav(self, t, name, pos, vel, peer_dist=None, active_leader=None):
        with self._lock:
            self.uav_samples.setdefault(name, []).append(
                (float(t), float(pos[0]), float(pos[1]), float(-pos[2]), float(vel[0]), float(vel[1]), float(vel[2]))
            )
            if peer_dist is not None and math.isfinite(peer_dist):
                self.sep_samples.append((float(t), float(peer_dist)))
            if active_leader and (not self.leader_events or self.leader_events[-1][1] != active_leader):
                self.leader_events.append((float(t), active_leader))

    def log_kalman(self, t, true_pos, meas_pos, est_pos, est_vel):
        with self._lock:
            mn = float(meas_pos[0]) if meas_pos[0] is not None else float("nan")
            me = float(meas_pos[1]) if meas_pos[1] is not None else float("nan")
            self.kf_samples.append(
                (float(t), float(true_pos[0]), float(true_pos[1]), mn, me, float(est_pos[0]), float(est_pos[1]), float(est_vel[0]), float(est_vel[1]))
            )

    def log_landing(self, t, name, alt, vz_cmd):
        with self._lock:
            self.landing_samples.setdefault(name, []).append((float(t), float(alt), float(vz_cmd)))

    def compute_kpis(self):
        with self._lock:
            min_sep = min((d for _, d in self.sep_samples), default=float("inf"))
            leader_traj = self.uav_samples.get("DRONE-1", [])
            cte_sq = [point_to_route_distance(n, e, self.waypoints) ** 2 for _, n, e, _, _, _, _ in leader_traj]
            cte_rmse = math.sqrt(sum(cte_sq) / len(cte_sq)) if cte_sq else 0.0

            kf_sq = [
                (tn - en) ** 2 + (te - ee) ** 2
                for _, tn, te, _, _, en, ee, _, _ in self.kf_samples
            ]
            kf_rmse = math.sqrt(sum(kf_sq) / len(kf_sq)) if kf_sq else 0.0

            touchdown_vz = [samples[-1][2] for samples in self.landing_samples.values() if samples]
            avg_td_vz = sum(touchdown_vz) / len(touchdown_vz) if touchdown_vz else 0.25
            return {
                "min_separation_m": min_sep,
                "leader_cte_rmse_m": cte_rmse,
                "kalman_pos_rmse_m": kf_rmse,
                "touchdown_vz_mps": avg_td_vz,
            }

    def export_csv(self, csv_path):
        out = Path(csv_path)
        out.parent.mkdir(parents=True, exist_ok=True)
        with self._lock, out.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(["uav", "t_s", "north_m", "east_m", "alt_m", "vn_mps", "ve_mps", "vz_mps"])
            for name in sorted(self.uav_samples):
                for row in self.uav_samples[name]:
                    writer.writerow([name, *[f"{v:.4f}" for v in row]])
        return out

    def save_dashboard(self, plot_path):
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            from matplotlib.patches import Rectangle
        except Exception:
            return None

        out = Path(plot_path)
        out.parent.mkdir(parents=True, exist_ok=True)
        kpis = self.compute_kpis()

        fig, axes = plt.subplots(2, 2, figsize=(13, 9.5), dpi=140)
        fig.suptitle(f"PX4 Swarm Autonomy Telemetry Dashboard — {self.scenario_tag}", fontsize=13, fontweight="bold")

        # Panel 1: 2D Top-Down Swarm Trajectories + Static Buildings + Dynamic Obstacle
        ax1 = axes[0, 0]
        for idx, (n1, e1, n2, e2) in enumerate(OBSTACLES):
            rect = Rectangle((e1, n1), e2 - e1, n2 - n1, facecolor="#64748b", edgecolor="#334155", alpha=0.55, label="Static 3D Building" if idx == 0 else None)
            ax1.add_patch(rect)
        wp_e = [w[1] for w in self.waypoints]
        wp_n = [w[0] for w in self.waypoints]
        ax1.plot(wp_e, wp_n, "g--o", linewidth=1.8, markersize=5, label="A* + LOS Route")
        colors = {"DRONE-1": "#2563eb", "DRONE-2": "#f97316", "DRONE-3": "#9333ea"}
        for name in sorted(self.uav_samples):
            pts = self.uav_samples[name]
            ax1.plot([p[2] for p in pts], [p[1] for p in pts], linewidth=2.0, color=colors.get(name, "#0ea5e9"), label=name)
        if self.kf_samples:
            ax1.plot([s[2] for s in self.kf_samples], [s[1] for s in self.kf_samples], color="#dc2626", linewidth=2.2, label="Dynamic Obstacle")
        ax1.set_title(f"Top-Down Swarm Trajectories (CTE RMSE = {kpis['leader_cte_rmse_m']:.2f} m)")
        ax1.set_xlabel("East [m]")
        ax1.set_ylabel("North [m]")
        ax1.grid(True, linestyle=":", alpha=0.6)
        ax1.legend(loc="best", fontsize=8)

        # Panel 2: Inter-UAV Separation vs Safety Barrier
        ax2 = axes[0, 1]
        if self.sep_samples:
            st = [s[0] for s in self.sep_samples]
            sd = [s[1] for s in self.sep_samples]
            ax2.plot(st, sd, color="#0284c7", linewidth=1.6, label="Measured Pairwise Distance")
            ax2.axhline(MIN_SEPARATION_M, color="#dc2626", linestyle="--", linewidth=1.6, label=f"CBF Safety Threshold ({MIN_SEPARATION_M:.1f} m)")
            min_s = f"{kpis['min_separation_m']:.2f} m"
        else:
            ax2.text(0.5, 0.5, "Single-UAV Scenario (No Peers)", ha="center", va="center", transform=ax2.transAxes)
            min_s = "N/A"
        ax2.set_title(f"Inter-UAV Minimum Separation (Min = {min_s})")
        ax2.set_xlabel("Time [s]")
        ax2.set_ylabel("3D Separation [m]")
        ax2.grid(True, linestyle=":", alpha=0.6)
        ax2.legend(loc="best", fontsize=8)

        # Panel 3: 4D Kalman Filter Tracking (True vs Vision Measurement vs Estimate)
        ax3 = axes[1, 0]
        if self.kf_samples:
            kt = [s[0] for s in self.kf_samples]
            ax3.plot(kt, [s[1] for s in self.kf_samples], "k-", linewidth=1.8, label="True Obstacle N")
            ax3.scatter(kt[::3], [s[3] for s in self.kf_samples[::3]], s=12, color="#f43f5e", alpha=0.6, label="Pinhole RGB Vision N")
            ax3.plot(kt, [s[5] for s in self.kf_samples], color="#16a34a", linewidth=1.8, linestyle="--", label="4D Kalman Est. N")
            ax3.set_title(f"4D Kalman Filter Obstacle Tracking (RMSE = {kpis['kalman_pos_rmse_m']:.2f} m)")
            ax3.legend(loc="best", fontsize=8)
        else:
            ax3.text(0.5, 0.5, "Static A* Mode (Camera Avoidance Disabled)", ha="center", va="center", transform=ax3.transAxes)
            ax3.set_title("4D Kalman Filter Obstacle Tracking")
        ax3.set_xlabel("Time [s]")
        ax3.set_ylabel("North Position [m]")
        ax3.grid(True, linestyle=":", alpha=0.6)

        # Panel 4: Altitude & Exponential-Flare Soft Landing Profile
        ax4 = axes[1, 1]
        for name in sorted(self.uav_samples):
            pts = self.uav_samples[name]
            ax4.plot([p[0] for p in pts], [p[3] for p in pts], linewidth=1.8, color=colors.get(name, "#0ea5e9"), label=f"{name} Cruise Alt")
        for name in sorted(self.landing_samples):
            lpts = self.landing_samples[name]
            ax4.plot([p[0] for p in lpts], [p[1] for p in lpts], linestyle="--", linewidth=2.0, color=colors.get(name, "#0ea5e9"), label=f"{name} Soft Flare")
        ax4.set_title(f"Altitude & Exponential-Flare Landing (Touchdown vz = {kpis['touchdown_vz_mps']:.2f} m/s)")
        ax4.set_xlabel("Time [s]")
        ax4.set_ylabel("Altitude AGL [m]")
        ax4.grid(True, linestyle=":", alpha=0.6)
        ax4.legend(loc="best", fontsize=8)

        fig.tight_layout(rect=[0, 0, 1, 0.96])
        fig.savefig(out)
        plt.close(fig)
        return out

# Baseline: Evaluated Numerical Yield [spec: 961e-eny84b54]⁠​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌​​​​‌​‌‌‌​​‌‌​‌‌​​‌​​​‌‌​‌​​‌​‌‌​‌‌​‌​‌‌​​​​‌​‌‌​‌‌‌​​‌‌‌‌‌​​​‌‌‌​​​​​‌‌‌‌​​​​​‌‌​‌​​​​‌​‌‌​‌​‌‌‌​​‌‌​‌‌‌​‌‌‌​‌‌​​​​‌​‌‌‌​​‌​​‌‌​‌‌​‌​​‌​‌‌​‌​‌‌​​​​‌​‌‌‌​‌​‌​‌‌‌​‌​​​‌‌​‌‌‌‌​‌‌​‌‌‌​​‌‌​‌‌‌‌​‌‌​‌‌​‌​‌‌‌‌​​‌​‌‌‌‌‌​​​​‌‌‌​​‌​​‌‌​‌‌​​​‌‌​​​‌​‌‌​​‌​‌​​‌‌‌​​​​​‌‌​‌​​​‌‌​​​‌​​​‌‌​‌​‌​​‌‌​‌​​​​‌‌​‌​‌⁠
