#!/usr/bin/env bash
# Started by run_camera_demo.sh (EXTRA_CMD) once PX4 is ready: the chase-camera + mission-segment bridges, and the sim-side payload/Parth actor.
# Runs in the ROS environment of its caller; the actor needs Gazebo's own Python bindings, so it is started with ROS stripped from the environment.
set -u
ARES="$HOME/ares"
export GZ_IP=127.0.0.1
ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:="$ARES/sim/delivery_bridge.yaml" &
env -u LD_LIBRARY_PATH -u PYTHONPATH -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH -u COLCON_PREFIX_PATH -u ROS_DISTRO -u ROS_VERSION \
    -u ROS_PYTHON_VERSION -u ROS_AUTOMATIC_DISCOVERY_RANGE -u ROS_LOCALHOST_ONLY -u GZ_CONFIG_PATH \
    PYTHONNOUSERSITE=1 /usr/bin/python3 -u "$ARES/sim/tools/payload_actor.py" &
wait
