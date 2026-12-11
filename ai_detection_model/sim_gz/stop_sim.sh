#!/bin/bash
# Stop the simulator and the sensor bridge started by run_mission_sim.sh / run_sim.sh (run in WSL).
pkill -f gz_bridge.py 2>/dev/null
pkill -f "gz sim" 2>/dev/null
sleep 2
pkill -9 -f "gz sim" 2>/dev/null
pgrep -fa "gz sim|gz_bridge" || echo "simulator stopped"
