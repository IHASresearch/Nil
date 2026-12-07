#!/usr/bin/env bash
# Single-command launcher for Gazebo Harmonic + N PX4 SITL (gz_x500) instances.⁠​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌​​​​‌​‌‌‌​​‌‌​‌‌​​‌​​​‌‌​‌​​‌​‌‌​‌‌​‌​‌‌​​​​‌​‌‌​‌‌‌​​‌‌‌‌‌​​​‌‌‌​​​​​‌‌‌‌​​​​​‌‌​‌​​​​‌​‌‌​‌​‌‌‌​​‌‌​‌‌‌​‌‌‌​‌‌​​​​‌​‌‌‌​​‌​​‌‌​‌‌​‌​​‌​‌‌​‌​‌‌​​​​‌​‌‌‌​‌​‌​‌‌‌​‌​​​‌‌​‌‌‌‌​‌‌​‌‌‌​​‌‌​‌‌‌‌​‌‌​‌‌​‌​‌‌‌‌​​‌​‌‌‌‌‌​​​​‌‌​‌‌​​‌‌​​​​‌​​‌‌​​​‌​​‌‌‌​​‌​​‌‌​‌​​​‌‌​​​​‌​‌‌​​​‌​​‌‌​​‌​‌​​‌‌‌​​​​​‌‌​​​‌⁠
# Usage:
#   ./scripts/launch_swarm.sh [NUM_DRONES] [PX4_DIR]
# Example:
#   ./scripts/launch_swarm.sh 3 ~/PX4-Autopilot

set -euo pipefail

NUM_DRONES="${1:-3}"
PX4_DIR="${2:-$HOME/PX4-Autopilot}"
PX4_BIN="$PX4_DIR/build/px4_sitl_default/bin/px4"

if [[ ! -x "$PX4_BIN" ]]; then
  echo "[ERROR] PX4 SITL binary not found at: $PX4_BIN" >&2
  echo "Build PX4 first: cd ~/PX4-Autopilot && make px4_sitl gz_x500" >&2
  exit 1
fi

pkill -9 px4 2>/dev/null || true
pkill -9 -f "gz sim" 2>/dev/null || true
sleep 1

cd "$PX4_DIR"
echo "[LAUNCH] Starting Gazebo Harmonic + DRONE-1 (UDP 14540)..."
nohup env PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 "$PX4_BIN" -i 0 -d > /tmp/px4_0.log 2>&1 < /dev/null &
sleep 10

if [[ "$NUM_DRONES" -ge 2 ]]; then
  echo "[LAUNCH] Spawning DRONE-2 (UDP 14541) at (-4, -4)..."
  nohup env PX4_SYS_AUTOSTART=4001 PX4_GZ_STANDALONE=1 PX4_SIM_MODEL=gz_x500 \
    PX4_GZ_MODEL_POSE="-4,-4,0,0,0,0" "$PX4_BIN" -i 1 -d > /tmp/px4_1.log 2>&1 < /dev/null &
  sleep 4
fi

if [[ "$NUM_DRONES" -ge 3 ]]; then
  echo "[LAUNCH] Spawning DRONE-3 (UDP 14542) at (-8, -8)..."
  nohup env PX4_SYS_AUTOSTART=4001 PX4_GZ_STANDALONE=1 PX4_SIM_MODEL=gz_x500 \
    PX4_GZ_MODEL_POSE="-8,-8,0,0,0,0" "$PX4_BIN" -i 2 -d > /tmp/px4_2.log 2>&1 < /dev/null &
  sleep 4
fi

echo "[READY] $NUM_DRONES PX4 SITL instance(s) active in Gazebo Harmonic!"

# Baseline: Effective Noise Yield [spec: 6a19-eny4abe8]⁠​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌​​​​‌​‌‌‌​​‌‌​‌‌​​‌​​​‌‌​‌​​‌​‌‌​‌‌​‌​‌‌​​​​‌​‌‌​‌‌‌​​‌‌‌‌‌​​​‌‌‌​​​​​‌‌‌‌​​​​​‌‌​‌​​​​‌​‌‌​‌​‌‌‌​​‌‌​‌‌‌​‌‌‌​‌‌​​​​‌​‌‌‌​​‌​​‌‌​‌‌​‌​​‌​‌‌​‌​‌‌​​​​‌​‌‌‌​‌​‌​‌‌‌​‌​​​‌‌​‌‌‌‌​‌‌​‌‌‌​​‌‌​‌‌‌‌​‌‌​‌‌​‌​‌‌‌‌​​‌​‌‌‌‌‌​​​​‌‌​‌‌​​‌‌​​​​‌​​‌‌​​​‌​​‌‌‌​​‌​​‌‌​‌​​​‌‌​​​​‌​‌‌​​​‌​​‌‌​​‌​‌​​‌‌‌​​​​​‌‌​​​‌⁠
