#!/bin/bash
# Start a building in Gazebo (headless) plus the sensor bridge, for a closed-loop AI search mission.
#
#   bash run_mission_sim.sh 137 [PORT] [--demo] [--gui]     # in WSL; then on Windows:
#   python sim_gz/ai/gz_mission.py --seed 137 [--demo]
#
#   --demo  presentation world: same building + a 3-D follow camera behind the robot (tools/make_demo_world.py)
#   --gui   also open the Gazebo 3-D window (WSLg); heavy on integrated graphics
#
# Ctrl-C stops the bridge and the simulator. Use test buildings (136-139) or new seeds (300+), never
# the training buildings, when reporting results.
HERE="$(cd "$(dirname "$0")" && pwd)"
SEED="${1:?usage: run_mission_sim.sh SEED [PORT] [--demo] [--gui]}"
shift
PORT=5599
DEMO=0
GUI=0
for arg in "$@"; do
  case "$arg" in
    --demo) DEMO=1 ;;
    --gui) GUI=1 ;;
    *) PORT="$arg" ;;
  esac
done
export GZ_SIM_RESOURCE_PATH="$HERE/models"
. "$HERE/gpu_env.sh"
cd "$HERE"
[ -f "worlds/building_s$SEED.sdf" ] || python3 tools/make_world.py --seed "$SEED"
WORLD="worlds/building_s$SEED.sdf"
if [ "$DEMO" = 1 ]; then
  python3 tools/make_demo_world.py --seed "$SEED" || exit 1
  WORLD="worlds/building_s${SEED}_demo.sdf"
fi
mkdir -p outputs
gz sim -s -r --headless-rendering -v 1 "$WORLD" > "outputs/mission_sim_s$SEED.log" 2>&1 &
SIM=$!
GUIPID=""
trap 'kill $SIM $GUIPID 2>/dev/null; sleep 2; kill -9 $SIM $GUIPID 2>/dev/null; pkill -9 -f "gz sim" 2>/dev/null' EXIT
echo "starting $WORLD (log: outputs/mission_sim_s$SEED.log) ..."
sleep 30
if grep -q "Unable to read file\|Error reading element" "outputs/mission_sim_s$SEED.log"; then
  echo "world failed to load, see outputs/mission_sim_s$SEED.log"; exit 1
fi
if [ "$GUI" = 1 ]; then
  gz sim -g -v 1 > "outputs/mission_gui_s$SEED.log" 2>&1 &
  GUIPID=$!
  echo "Gazebo window starting (follow the robot: right-click 'morphobot' in the entity tree -> Follow)"
fi
cd tools && python3 gz_bridge.py --port "$PORT"
