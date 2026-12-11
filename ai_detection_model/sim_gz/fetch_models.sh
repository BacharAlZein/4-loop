#!/bin/bash
# Download the five survivor models from Gazebo Fuel into the local cache (~/.gz/fuel), once, so a world loads
# without waiting on the network (run_mission_sim.sh gives the world 30 s to start).
for m in "Rescue Randy" "Survivor Female" "FemaleVisitor" "Nurse" "Scrubs"; do
  echo "== $m"
  gz fuel download -v 1 -u "https://fuel.gazebosim.org/1.0/OpenRobotics/models/${m// /%20}" || echo "   FAILED: $m"
done
echo "== cache:"; ls ~/.gz/fuel/fuel.gazebosim.org/openrobotics/models/ 2>/dev/null
