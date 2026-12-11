#!/bin/bash
# Capture the training dataset: one random building per seed, N samples each (WSL, Gazebo Harmonic).
#
#   bash capture_all.sh                    # seeds 100..139, 300 samples each -> ../data/sim_gz/s<seed>
#   bash capture_all.sh 140 149 300        # more buildings later
#
# Seed ranges keep the splits apart: 100-131 train, 132-135 validation, 136-139 test (buildings never
# seen in training). Seeds already captured in full are skipped, so the script can be re-run after a stop.
HERE="$(cd "$(dirname "$0")" && pwd)"
FIRST="${1:-100}"; LAST="${2:-139}"; N="${3:-300}"
OUT="$HERE/../data/sim_gz"
LOG="$OUT/capture_log.txt"
export GZ_SIM_RESOURCE_PATH="$HERE/models"
. "$HERE/gpu_env.sh"
mkdir -p "$OUT"
cd "$HERE"
echo "=== capture $FIRST..$LAST x $N  started $(date)" | tee -a "$LOG"
for SEED in $(seq "$FIRST" "$LAST"); do
  DST="$OUT/s$SEED"
  have=$(ls "$DST/labels" 2>/dev/null | wc -l)
  if [ "$have" -ge "$N" ]; then echo "s$SEED: already $have, skip" | tee -a "$LOG"; continue; fi
  rm -rf "$DST"
  python3 tools/make_world.py --seed "$SEED" | tee -a "$LOG"
  cp "worlds/building_s$SEED.json" "$OUT/building_s$SEED.json"
  gz sim -s -r --headless-rendering -v 1 "worlds/building_s$SEED.sdf" > "$OUT/sim_s$SEED.log" 2>&1 &
  SIM=$!
  sleep 35
  if grep -q "Unable to read file\|Error reading element" "$OUT/sim_s$SEED.log"; then
    echo "s$SEED: world failed to load, skipped (see sim_s$SEED.log)" | tee -a "$LOG"
    kill -9 $SIM 2>/dev/null; pkill -9 -f "gz sim" 2>/dev/null; sleep 2; continue
  fi
  ( cd tools && timeout 1800 python3 capture_dataset.py --world "../worlds/building_s$SEED" --n "$N" --out "$DST" ) \
      >> "$LOG" 2>&1
  status=$?
  kill $SIM 2>/dev/null; sleep 3; kill -9 $SIM 2>/dev/null; pkill -9 -f "gz sim" 2>/dev/null; sleep 2
  echo "s$SEED: exit $status, $(ls "$DST/labels" 2>/dev/null | wc -l) samples  $(date +%H:%M)" | tee -a "$LOG"
done
echo "=== done $(date)" | tee -a "$LOG"
