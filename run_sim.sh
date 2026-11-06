#!/usr/bin/env bash
# ARES: relaunch PX4 SITL + Gazebo x500 + QGroundControl (inside WSL2/WSLg).
# Usage:  ~/ares/run_sim.sh            # default: render on the NVIDIA GPU via D3D12
#         USE_GPU=0 ~/ares/run_sim.sh  # CPU software rendering (llvmpipe) override
#         HEADLESS=1 ~/ares/run_sim.sh # no Gazebo window (fallback)
#         BUSCH=1 ~/ares/run_sim.sh    # start at Rutgers Busch Student Center
set -e

if [ "${USE_GPU:-1}" = "1" ]; then
  export GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
fi
if [ "${BUSCH:-0}" = "1" ]; then
  export PX4_HOME_LAT=40.52333 PX4_HOME_LON=-74.45886 PX4_HOME_ALT=30
fi

# Start QGroundControl if it is not already running (it listens on UDP 14550).
if ! pgrep -f 'usr/bin/QGroundControl' >/dev/null; then
  (cd ~/ares/qgc && APPIMAGE_EXTRACT_AND_RUN=1 nohup ./QGroundControl-x86_64.AppImage \
     > ~/ares/logs/qgc.log 2>&1 &)
fi

# Start PX4 + Gazebo in the foreground; you get the interactive pxh> console.
cd ~/ares/PX4-Autopilot
exec make px4_sitl gz_x500
