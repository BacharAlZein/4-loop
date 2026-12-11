#!/bin/bash
# Run the Gazebo building simulation (WSL Ubuntu 24.04, Gazebo Harmonic).
#
#   bash run_sim.sh                 # seed 0, with the Gazebo window (WSLg)
#   bash run_sim.sh 7               # another building
#   bash run_sim.sh 7 headless      # no window; checks every sensor and saves samples to outputs/check_s7
#
# Drive it from another WSL terminal:
#   gz topic -t /cmd_vel -m gz.msgs.Twist -p "linear: {x: 0.3}, angular: {z: 0.0}"
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
SEED="${1:-0}"
MODE="${2:-gui}"
export GZ_SIM_RESOURCE_PATH="$HERE/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
. "$HERE/gpu_env.sh"
cd "$HERE"
python3 tools/make_world.py --seed "$SEED"
WORLD="worlds/building_s${SEED}.sdf"

if [ "$MODE" = "headless" ]; then
  mkdir -p outputs
  gz sim -s -r --headless-rendering -v 3 "$WORLD" > "outputs/sim_s${SEED}.log" 2>&1 &
  SIM=$!
  trap 'kill $SIM 2>/dev/null; wait $SIM 2>/dev/null' EXIT
  sleep "${WARMUP:-25}"
  gz topic -t /cmd_vel -m gz.msgs.Twist -p "linear: {x: 0.3}" || true
  python3 tools/check_sensors.py --secs 8 --out "outputs/check_s${SEED}"
else
  gz sim -r "$WORLD"
fi
