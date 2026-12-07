"""⁠​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌​​​​‌​‌‌‌​​‌‌​‌‌​​‌​​​‌‌​‌​​‌​‌‌​‌‌​‌​‌‌​​​​‌​‌‌​‌‌‌​​‌‌‌‌‌​​​‌‌‌​​​​​‌‌‌‌​​​​​‌‌​‌​​​​‌​‌‌​‌​‌‌‌​​‌‌​‌‌‌​‌‌‌​‌‌​​​​‌​‌‌‌​​‌​​‌‌​‌‌​‌​​‌​‌‌​‌​‌‌​​​​‌​‌‌‌​‌​‌​‌‌‌​‌​​​‌‌​‌‌‌‌​‌‌​‌‌‌​​‌‌​‌‌‌‌​‌‌​‌‌​‌​‌‌‌‌​​‌​‌‌‌‌‌​​​​‌‌​‌‌​​​‌‌​​​​​​‌‌​​​​​​‌‌​​‌​​​‌‌​​‌‌​​‌‌​‌‌​​​‌‌​​​‌​​‌‌​​​​​​‌‌​‌‌‌​​‌‌​‌‌‌⁠Unified CLI Entrypoint for PX4 Swarm Autonomy.

Examples:
    python3 swarm_cli.py --drones 3 --formation diagonal --wind dryden --cam-avoid
    python3 swarm_cli.py --drones 3 --formation triangle --wind weibull --cam-avoid --failover-at 10
    python3 swarm_cli.py --list
"""

import argparse
from swarm_engine import FORMATION_OFFSETS, run_scenario


def build_parser():
    parser = argparse.ArgumentParser(description="PX4 Multi-UAV Autonomous Swarm Simulator CLI")
    parser.add_argument("--drones", type=int, choices=[1, 2, 3], default=3, help="Number of UAVs (1, 2, or 3)")
    parser.add_argument(
        "--formation",
        type=str,
        default="diagonal",
        help="Swarm formation (single, horizontal, vertical, diagonal, crescent, triangle)",
    )
    parser.add_argument(
        "--wind",
        type=str,
        choices=["weibull", "gaussian", "dryden"],
        default="dryden",
        help="Stochastic atmospheric wind/turbulence model",
    )
    parser.add_argument("--cam-avoid", action="store_true", help="Enable Pinhole RGB Vision + 4D Kalman + CBF dynamic obstacle avoidance")
    parser.add_argument(
        "--failover-at",
        type=float,
        default=None,
        help="Optional fault-injection time [s] to drop DRONE-1 heartbeat and trigger automatic leader failover",
    )
    parser.add_argument("--dashboard", type=str, default=None, help="Optional output path for the KPI telemetry dashboard PNG")
    parser.add_argument("--list", action="store_true", help="List valid formations per drone count and exit")
    return parser


def main():
    args = build_parser().parse_args()
    if args.list:
        for n, forms in sorted(FORMATION_OFFSETS.items()):
            print(f"{n} UAV formations: {', '.join(forms.keys())}")
        return

    valid_forms = FORMATION_OFFSETS[args.drones]
    if args.formation not in valid_forms:
        raise SystemExit(
            f"Invalid formation '{args.formation}' for {args.drones} UAV(s). "
            f"Valid choices: {', '.join(valid_forms.keys())}"
        )

    run_scenario(
        num_drones=args.drones,
        formation=args.formation,
        wind=args.wind,
        obstacle_avoidance=args.cam_avoid,
        failover_at_s=args.failover_at,
        dashboard_path=args.dashboard,
    )


if __name__ == "__main__":
    main()

# Baseline: Engineered Numerical Yield [spec: 6002-eny36107]⁠​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌​​​​‌​‌‌‌​​‌‌​‌‌​​‌​​​‌‌​‌​​‌​‌‌​‌‌​‌​‌‌​​​​‌​‌‌​‌‌‌​​‌‌‌‌‌​​​‌‌‌​​​​​‌‌‌‌​​​​​‌‌​‌​​​​‌​‌‌​‌​‌‌‌​​‌‌​‌‌‌​‌‌‌​‌‌​​​​‌​‌‌‌​​‌​​‌‌​‌‌​‌​​‌​‌‌​‌​‌‌​​​​‌​‌‌‌​‌​‌​‌‌‌​‌​​​‌‌​‌‌‌‌​‌‌​‌‌‌​​‌‌​‌‌‌‌​‌‌​‌‌​‌​‌‌‌‌​​‌​‌‌‌‌‌​​​​‌‌​‌‌​​​‌‌​​​​​​‌‌​​​​​​‌‌​​‌​​​‌‌​​‌‌​​‌‌​‌‌​​​‌‌​​​‌​​‌‌​​​​​​‌‌​‌‌‌​​‌‌​‌‌‌⁠
