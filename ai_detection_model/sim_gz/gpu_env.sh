# Sourced by the sim_gz launch scripts. In WSL, render Gazebo on the GPU through Mesa's D3D12 driver instead of
# llvmpipe (software). On a laptop with two GPUs, pick the discrete one by a substring of its name:
#   SIM_GPU="5500M" (default here; RX 5500M laptop)  -  set SIM_GPU="" to let Mesa choose.
# Check with:  GALLIUM_DRIVER=d3d12 glxinfo -B | grep renderer
if [ -e /dev/dxg ]; then
  export GALLIUM_DRIVER="${GALLIUM_DRIVER:-d3d12}"
  SIM_GPU="${SIM_GPU-5500M}"
  if [ -n "$SIM_GPU" ]; then
    export MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-$SIM_GPU}"
  fi
fi
