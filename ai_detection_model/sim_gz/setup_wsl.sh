#!/bin/bash
# One-time setup of WSL Ubuntu 24.04 for sim_gz: Gazebo Harmonic (gz-sim 8) + its Python bindings.
#
#   Windows (admin PowerShell, then restart):  wsl --install -d Ubuntu-24.04
#   then, as root inside WSL:                   bash sim_gz/setup_wsl.sh
#
# Follows https://gazebosim.org/docs/harmonic/install_ubuntu (OSRF apt repository). Safe to re-run.
set -e
export DEBIAN_FRONTEND=noninteractive
if [ "$(id -u)" != 0 ]; then echo "run as root: sudo bash $0"; exit 1; fi

apt-get update
apt-get install -y curl gnupg lsb-release ca-certificates python3-numpy mesa-utils
curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] \
http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" > /etc/apt/sources.list.d/gazebo-stable.list
apt-get update
apt-get install -y gz-harmonic python3-gz-transport13 python3-gz-msgs10

echo "=== checks"
gz sim --versions
python3 -c "from gz.transport13 import Node; from gz.msgs10.image_pb2 import Image; import numpy; \
print('gz Python bindings OK, numpy', numpy.__version__)"
glxinfo -B 2>/dev/null | grep -E "OpenGL renderer|OpenGL version" || echo "glxinfo: no display (fine for headless)"
echo "=== done: try   bash sim_gz/run_mission_sim.sh 137 --demo"
