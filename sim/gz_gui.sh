#!/usr/bin/env bash
# Start the Gazebo GUI with the SYSTEM Gazebo (ROS stripped from the environment, same reason as launch_sim.sh) and
# the same resource path as the server. Usage: sim/gz_gui.sh   (needs the server already running)
unset LD_LIBRARY_PATH GZ_CONFIG_PATH GZ_SIM_RESOURCE_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH \
      ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_AUTOMATIC_DISCOVERY_RANGE ROS_LOCALHOST_ONLY
PATH=$(printf '%s' "$PATH" | tr ':' '\n' | grep -v '^/opt/ros' | paste -sd:)
export GZ_IP=127.0.0.1
[ "${USE_GPU:-1}" = "1" ] && export GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
set +u; . "$HOME/ares/sim/ares_env.sh"
exec gz sim -g
