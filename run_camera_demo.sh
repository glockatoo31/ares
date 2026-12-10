#!/usr/bin/env bash
# ARES camera demo: one command that starts
#   Mars world + ares_x500 (PX4 SITL, D435i-like camera) + Micro XRCE-DDS Agent + QGroundControl (if not open)
#   + ROS 2 camera bridge/shim/TF + rqt_image_view (colour) + RViz2 (colour, depth cloud, TF) + Gazebo GUI (last)
#   + the ares_offboard node (arm -> takeoff -> hover -> square -> land).
#   Ctrl+C once  : the drone is told to land, then everything is shut down.
#   Ctrl+C twice : shut everything down immediately (no landing).
#
# Usage:  ~/ares/run_camera_demo.sh                              # default: square, 2 m height, 8 m sides, 6 s hover
#         ~/ares/run_camera_demo.sh -p mission:=hover -p height:=3.0 -p hover_time:=20.0
#   (anything you pass is handed to the node as ROS parameters, see SETUP_LOG.md Task D for the list)
# Env options:  GUI=0 (no Gazebo window)   VIEWERS=0 (no RViz2 / rqt_image_view)   USE_GPU=0 (CPU rendering)
#               BUSCH=1 (start at Busch Student Center)   CLOUD_RATE=10.0 CLOUD_DECIMATION=2 (point cloud load)
#               EXTRA_CMD='<command>' runs a helper alongside the mission after PX4 is ready (used by run_delivery_video.sh)
# Logs: ~/ares/logs/camera_demo_{agent,qgc,sim,camera,rviz,rqt,gui,node}.log
#
# Why it is built this way (all measured, see SETUP_LOG.md Tasks 3-E/3-F):
#  * Gazebo + PX4 are started by sim/launch_sim.sh in a ROS-free environment (ROS's vendored Gazebo made the sim ~2x slower);
#  * the Gazebo GUI starts LAST (it crashed in the NVIDIA D3D12 driver when started alongside the other viewers);
#  * a FRESH simulator every run (the Gazebo GUI leaks ~6 GB/hour).
set -u

ARES="$HOME/ares"
LOGS="$ARES/logs"
mkdir -p "$LOGS"
GUI="${GUI:-1}"; VIEWERS="${VIEWERS:-1}"
# VIO=virtual (default): the emulated VIO from ares_virtual_sensors.  VIO=openvins: REAL visual-inertial odometry (OpenVINS on the rendered
# colour images + IMU, ares_vio package, needs ~/ares/ov_ws built); it forces the camera bridge on (colour image only, no point cloud).
VIO="${VIO:-virtual}"; CAM_ARGS=""; VIO_TOPIC=/virtual/vio/odom
if [ "$VIO" = "openvins" ]; then CAMERA=1; CAM_ARGS="publish_cloud:=false"; VIO_TOPIC=/vio/odom; fi

# ---------- environment (works from a bare terminal) ----------
export DISPLAY="${DISPLAY:-:0}"
export WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-0}"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/mnt/wslg/runtime-dir}"
export GZ_IP=127.0.0.1
if [ "${USE_GPU:-1}" = "1" ]; then
  export GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
fi
if [ "${BUSCH:-0}" = "1" ]; then
  export PX4_HOME_LAT=40.52333 PX4_HOME_LON=-74.45886 PX4_HOME_ALT=30
fi
# ROS's setup.bash reads unset variables, so strict mode must be off while sourcing it.
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$ARES/ros2_ws/install/setup.bash"
if [ "$VIO" = "openvins" ]; then
  [ -f "$ARES/ov_ws/install/setup.bash" ] || { echo "ERROR: VIO=openvins but ~/ares/ov_ws is not built (SETUP_LOG.md, OpenVINS)"; exit 1; }
  source "$ARES/ov_ws/install/setup.bash"
fi
set -u

# ---------- pre-flight checks ----------
for tool in MicroXRCEAgent ros2 rviz2 gz; do
  command -v "$tool" >/dev/null || { echo "ERROR: '$tool' not found (see SETUP_LOG.md)"; exit 1; }
done
for f in "$ARES/sim/launch_sim.sh" "$ARES/sim/models/ares_x500/model.sdf" "$ARES/sim/ares.rviz" "$ARES/ros2_ws/install/ares_camera/share/ares_camera/launch/camera.launch.py" "$ARES/sim/sim_bridge.yaml"; do
  [ -e "$f" ] || { echo "ERROR: missing $f (see SETUP_LOG.md Tasks 3-A..3-E; run python3 ~/ares/sim/tools/build_ares_x500.py and colcon build)"; exit 1; }
done
OLD=$(pgrep -f -a '^(gz sim|/home/build/ares/PX4-Autopilot/build/px4_sitl_default/bin/px4|MicroXRCEAgent|/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge|rviz2|python3 .*/rqt_view.py|/usr/bin/python3 .*/ares_camera/)' || true)
if [ -n "$OLD" ]; then
  echo "ERROR: an old simulator/agent/viewer is still running:"; echo "$OLD" | cut -c1-110
  echo "Stop it first (e.g. pkill -x px4; pkill -x MicroXRCEAgent; pkill -x rviz2; pkill -f '^gz sim'; or just run this script's cleanup by ending that demo)"
  exit 1
fi
AVAIL=$(free -m | awk 'NR==2{print $7}')
if [ "$AVAIL" -lt 3500 ]; then
  echo "WARNING: only ${AVAIL} MiB RAM available; the camera demo needs ~3.5 GB. Consider 'wsl --shutdown' from Windows."
fi
rm -f /tmp/px4_lock-0 /tmp/px4-sock-0

# ---------- process management ----------
PIDS=()          # process-group leaders we started (each via setsid)
NODE_PID=""
BRIDGE_PID=""
STARTED_QGC=0
STOP_REQUESTS=0
CLEANED=0
FORCE=0

start_group() {  # start_group <logfile> <command...>  -> sets LAST_PID
  local log="$1"; shift
  setsid "$@" > "$log" 2>&1 < /dev/null &
  LAST_PID=$!
  PIDS+=("$LAST_PID")
  # forget the job so bash does not print "Killed ..." notices at shutdown (the node is the one process we `wait` on)
  [ "${NODE_GROUP:-0}" = "1" ] || disown "$LAST_PID" 2>/dev/null
}

on_signal() {
  STOP_REQUESTS=$((STOP_REQUESTS + 1))
  echo ">>> (signal received, request #$STOP_REQUESTS, node running: ${NODE_PID:-no})" >&2
  if [ -n "$NODE_PID" ] && kill -0 "$NODE_PID" 2>/dev/null; then
    if [ "$STOP_REQUESTS" -eq 1 ]; then
      echo; echo ">>> Ctrl+C: asking the drone to land (press Ctrl+C again to quit immediately)..."
      kill -INT "$NODE_PID" 2>/dev/null
    else
      echo; echo ">>> Second Ctrl+C: shutting everything down NOW."
      kill -INT "$NODE_PID" 2>/dev/null   # the node's own second-signal path
      FORCE=1
    fi
  elif [ "$STOP_REQUESTS" -eq 1 ] && [ -n "$BRIDGE_PID" ] && kill -0 "$BRIDGE_PID" 2>/dev/null; then
    echo; echo ">>> Client already stopped; the bridge is landing the drone. Ctrl+C again to quit immediately."
  else
    FORCE=1
  fi
}
trap on_signal INT TERM

cleanup() {
  [ "$CLEANED" = "1" ] && return
  CLEANED=1
  trap '' INT TERM
  echo ">>> Shutting everything down (viewers, camera nodes, simulator, agent, QGC)..."
  for pid in "${PIDS[@]}"; do kill -TERM -- "-$pid" 2>/dev/null; done
  pkill -x rviz2 2>/dev/null
  pkill -x px4 2>/dev/null
  for p in $(pgrep -f '^gz sim'); do kill "$p" 2>/dev/null; done
  for _ in 1 2 3 4 5 6 7 8 9 10; do
    pgrep -f '^gz sim' >/dev/null || pgrep -x px4 >/dev/null || pgrep -x MicroXRCEAgent >/dev/null || pgrep -x rviz2 >/dev/null || \
      pgrep -f '/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge' >/dev/null || break
    sleep 1
  done
  for pid in "${PIDS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null; done
  pkill -KILL -x px4 2>/dev/null
  pkill -KILL -x rviz2 2>/dev/null
  for p in $(pgrep -f '^gz sim'); do kill -KILL "$p" 2>/dev/null; done
  pkill -KILL -x MicroXRCEAgent 2>/dev/null
  for p in $(pgrep -f '^(/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge|/usr/bin/python3 .*/ares_camera/|python3 .*/rqt_view.py)'); do kill -KILL "$p" 2>/dev/null; done
  if [ "$STARTED_QGC" = "1" ]; then
    for p in $(pgrep -f 'appimage_extracted.*/usr/bin/QGroundControl'); do kill "$p" 2>/dev/null; done
    sleep 1
    for p in $(pgrep -f 'appimage_extracted.*/usr/bin/QGroundControl'); do kill -KILL "$p" 2>/dev/null; done
  fi
  if [ -n "${RECORD_DIR:-}" ] && [ -f "$RECORD_DIR/.start" ]; then
    U=$(find "$ARES/PX4-Autopilot/build/px4_sitl_default/rootfs/log" -name '*.ulg' -newer "$RECORD_DIR/.start" 2>/dev/null | sort | tail -1)
    if [ -n "$U" ]; then cp "$U" "$RECORD_DIR/flight.ulg" && echo ">>> PX4 ulog saved: $U"; else echo ">>> WARNING: no new ulog found"; fi
  fi
  rm -f /tmp/px4_lock-0 /tmp/px4-sock-0
  LEFT=$(pgrep -a -f '^(gz sim|/home/build/ares/PX4-Autopilot/build/px4_sitl_default/bin/px4|MicroXRCEAgent|rviz2|/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge|/usr/bin/python3 .*/ares_camera/|python3 .*/rqt_view.py)' || true)   # anchored: must not match a shell whose command line merely mentions these names
  if [ -n "$LEFT" ]; then echo "WARNING: leftover processes:"; echo "$LEFT" | cut -c1-100; else echo ">>> Clean: nothing left running."; fi
}
trap cleanup EXIT

wait_for() {  # wait_for <seconds> <description> <command...>
  local limit="$1" what="$2"; shift 2
  local t0=$SECONDS      # real elapsed seconds (a loop counter drifts when the checked command itself is slow)
  while ! "$@" >/dev/null 2>&1; do
    sleep 1
    if [ "$FORCE" = "1" ]; then return 2; fi
    if [ $((SECONDS - t0)) -ge "$limit" ]; then echo "ERROR: timed out after ${limit}s waiting for: $what"; return 1; fi
  done
  return 0   # (without this the function returns the status of the loop's last test)
}

# ---------- 1. DDS agent ----------
echo ">>> [1/7] Starting Micro XRCE-DDS Agent (UDP 8888)..."
start_group "$LOGS/camera_demo_agent.log" MicroXRCEAgent udp4 -p 8888

# ---------- 2. QGroundControl (PX4 will not arm without a GCS link) ----------
if pgrep -f 'appimage_extracted.*/usr/bin/QGroundControl' >/dev/null; then
  echo ">>> [2/7] QGroundControl already running; leaving it alone."
else
  echo ">>> [2/7] Starting QGroundControl..."
  ( cd "$ARES/qgc" && APPIMAGE_EXTRACT_AND_RUN=1 setsid ./QGroundControl-x86_64.AppImage \
      > "$LOGS/camera_demo_qgc.log" 2>&1 < /dev/null & )
  STARTED_QGC=1
fi

# ---------- 3. Gazebo (Mars world) + PX4 SITL with ares_x500 ----------
echo ">>> [3/7] Starting Mars world + PX4 SITL + ares_x500 (takes ~45-60 s)..."
# stdin is kept open (tail) so the pxh> console does not exit; nothing is typed into it. No GUI here: it starts last (step 6).
# PX4's shell reads stdin: the parameters in sim/px4_params.txt (override with PX4_PARAMS_FILE=...) are typed into it once PX4 has booted,
# then the pipe stays open (tail) so the pxh> console does not exit. The PX4 source tree is not touched.
# BASELINE=mars (default): PX4 flies on VIO (external vision) + lidar height + IMU, no GNSS/magnetometer/barometer (sim/px4_params_mars.txt).
# BASELINE=partial: baro off and lidar height, but GNSS and magnetometer still on (sim/px4_params_partial.txt).
BASELINE="${BASELINE:-mars}"
# the real VIO (OpenVINS) delivers an almost current pose, so by default it has its own EKF2_EV_DELAY (see the header of that file);
# an explicit PX4_PARAMS_FILE from the caller always wins
if [ -z "${PX4_PARAMS_FILE:-}" ] && [ "$VIO" = "openvins" ] && [ "$BASELINE" = "mars" ]; then PX4_PARAMS_FILE="$ARES/sim/px4_params_mars_openvins.txt"; fi
PX4_PARAMS_FILE="${PX4_PARAMS_FILE:-$ARES/sim/px4_params_$BASELINE.txt}"
start_group "$LOGS/camera_demo_sim.log" bash -c "{ '$ARES/sim/px4_param_feed.sh' '$PX4_PARAMS_FILE'; exec tail -f /dev/null; } | HEADLESS=1 MODEL=ares_x500 '$ARES/sim/launch_sim.sh'"
wait_for 200 "/fmu topics in ROS 2 (PX4 booted and the agent is connected; see $LOGS/camera_demo_sim.log)" \
  bash -c 'ros2 topic list 2>/dev/null | grep -q "/fmu/out/vehicle_status_v1"' || { echo "Last sim log lines:"; tail -n 8 "$LOGS/camera_demo_sim.log" | cut -c1-140; exit 1; }
echo "    ROS 2 sees PX4's /fmu topics. (PX4 is not 'ready for takeoff' until the VIO reaches it: waiting happens in step 6b2.)"

# ---------- 4. camera: bridge + shim + static TF (CAMERA=0: only the static TF, no image/cloud bridging: lighter, used for datasets) ----------
if [ "${CAMERA:-1}" = "1" ]; then
echo ">>> [4/7] Starting camera bridge, realsense-compatibility shim and static TF..."
start_group "$LOGS/camera_demo_camera.log" ros2 launch ares_camera camera.launch.py \
    "cloud_rate_hz:=${CLOUD_RATE:-10.0}" "cloud_decimation:=${CLOUD_DECIMATION:-2}" $CAM_ARGS
wait_for 40 "camera topics (/camera/camera/color/image_raw)" \
  bash -c 'ros2 topic list 2>/dev/null | grep -q "^/camera/camera/color/image_raw$" && { [ -n "$0" ] || ros2 topic list 2>/dev/null | grep -q "^/camera/camera/depth/color/points$"; }' "$CAM_ARGS" || exit 1
echo "    Camera topics are up (/camera/camera/...)."
else
echo ">>> [4/7] CAMERA=0: static camera TF only (no image bridging)."
start_group "$LOGS/camera_demo_camera.log" ros2 run ares_camera camera_tf --ros-args -p spec_path:="$ARES/sim/camera_spec.yaml"
sleep 2
fi

# ---------- 4b. /clock + ground truth bridge (sim time for the ROS side; truth is for sensor emulators / evaluation only) ----------
start_group "$LOGS/camera_demo_simbridge.log" ros2 launch ares_virtual_sensors sim_bridges.launch.py ${SB_ARGS:-}
wait_for 60 "/clock and /sim/ground_truth/odom" \
  bash -c 'ros2 topic list 2>/dev/null | grep -q "^/clock$" && ros2 topic list 2>/dev/null | grep -q "^/sim/ground_truth/odom$"' || exit 1
echo "    /clock and /sim/ground_truth/odom are up."

# ---------- 5. viewers ----------
if [ "$VIEWERS" = "1" ]; then
  echo ">>> [5/7] Starting rqt_image_view (colour, left) and RViz2 (right: colour image, depth cloud, TF)..."
  start_group "$LOGS/camera_demo_rqt.log" python3 "$ARES/sim/tools/rqt_view.py" /camera/camera/color/image_raw
  start_group "$LOGS/camera_demo_rviz.log" rviz2 -d "$ARES/sim/ares.rviz"
  sleep 8
else
  echo ">>> [5/7] VIEWERS=0: not starting RViz2 / rqt_image_view."
fi

# ---------- 6. Gazebo GUI, last ----------
if [ "$GUI" = "1" ]; then
  echo ">>> [6/7] Starting the Gazebo window (last, on purpose)..."
  start_group "$LOGS/camera_demo_gui.log" "$ARES/sim/gz_gui.sh"
  for _ in $(seq 25); do
    [ "$FORCE" = "1" ] && break
    gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 2000 \
       --req 'data: "ares_x500_0"' 2>/dev/null | grep -q true && \
    gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 2000 \
       --req 'x: -4 y: 0 z: 2' >/dev/null 2>&1 && { echo "    Gazebo camera is following the drone."; break; }
    sleep 2
  done
else
  echo ">>> [6/7] GUI=0: not starting the Gazebo window."
fi

# ---------- 6b. virtual sensors (VIO, depth range, lidar): needed BEFORE arming when PX4 flies on the VIO ----------
echo ">>> [6b] Starting ares_virtual_sensors (VS_ARGS='${VS_ARGS:-}')..."
start_group "$LOGS/camera_demo_vs.log" ros2 launch ares_virtual_sensors virtual_sensors.launch.py camera_tf:=false ${VS_ARGS:-}
wait_for 40 "/virtual/vio/odom" bash -c 'ros2 topic list 2>/dev/null | grep -q "^/virtual/vio/odom$"' || exit 1
FWD=false; [ "$BASELINE" = "mars" ] && FWD=true
if [ "$VIO" = "openvins" ]; then
  echo ">>> [6b] VIO=openvins: starting OpenVINS (colour camera + IMU) and its adapter; waiting for the first /vio/odom (initialises on the pad)..."
  start_group "$LOGS/camera_demo_vio.log" ros2 launch ares_vio openvins.launch.py
  wait_for "${VIO_WAIT:-120}" "/vio/odom from OpenVINS (see $LOGS/camera_demo_vio.log)" \
    bash -c 'timeout 5 ros2 topic echo --once /vio/odom >/dev/null 2>&1' || { echo "Last VIO log lines:"; tail -n 8 "$LOGS/camera_demo_vio.log" | cut -c1-150; exit 1; }
  echo "    OpenVINS is publishing /vio/odom."
fi
echo "    virtual sensors are up; forwarding the VIO to PX4 as external vision: $FWD"
sleep 3

# ---------- 6b2. ares_bridge FIRST (it forwards the VIO to PX4), then wait until PX4 is ready ----------
# PX4 only reports "Ready for takeoff" once EKF2 has a horizontal position source; with BASELINE=mars that is the VIO forwarded by the bridge.
# The bridge stays in WAIT_CMD (nothing sent to PX4 except the VIO) until the mission client publishes its first setpoint.
# Run the executables directly (not via `ros2 run`): we must signal and wait on the REAL processes.
BRIDGE_EXE="$ARES/ros2_ws/install/ares_bridge/lib/ares_bridge/ares_bridge"
CLIENT_EXE="${CLIENT_EXE:-$ARES/ros2_ws/install/ares_offboard/lib/ares_offboard/square_client}"   # override to run a test scenario (scripts/test_bridge_paths.py)
for f in "$BRIDGE_EXE" "$CLIENT_EXE"; do
  [ -x "$f" ] || { echo "ERROR: $f not found; build with: cd ~/ares/ros2_ws && colcon build (SETUP_LOG.md, ares_bridge)"; exit 1; }
done
NODE_GROUP=1   # keep the bridge/client as waitable children
start_group "$LOGS/camera_demo_bridge.log" "$BRIDGE_EXE" --ros-args -p exit_after_land:=${EXIT_AFTER_LAND:-true} -p use_sim_time:=true -p forward_vio:=$FWD -p vio_topic:=$VIO_TOPIC
BRIDGE_PID=$LAST_PID
tail -n +1 -f "$LOGS/camera_demo_bridge.log" --pid="$BRIDGE_PID" 2>/dev/null | sed -u 's/\x1b\[[0-9;]*m//g' &
TAIL1=$!
wait_for 150 "PX4 'Ready for takeoff' (needs Gazebo + QGC + the VIO; see $LOGS/camera_demo_sim.log)" \
  grep -q 'Ready for takeoff' "$LOGS/camera_demo_sim.log" || { echo "Last sim log lines:"; tail -n 8 "$LOGS/camera_demo_sim.log" | cut -c1-140; exit 1; }
echo "    PX4 is ready."

# ---------- 6b3. EXTRA_CMD: any extra helper to run alongside the mission (e.g. sim/tools/delivery_support.sh); killed with everything else ----------
if [ -n "${EXTRA_CMD:-}" ]; then
  echo ">>> [6b3] Starting extra helper: $EXTRA_CMD"
  start_group "$LOGS/camera_demo_extra.log" bash -c "$EXTRA_CMD"
  sleep "${EXTRA_WAIT:-6}"
fi

# ---------- 6c. rosbag recording (RECORD_DIR=<dir>): topics from scripts/dataset_topics.txt, on sim time; the PX4 ulog is copied at the end ----------
REC_PID=""
stop_recorder() {
  [ -n "$REC_PID" ] || return 0
  kill -INT -- "-$REC_PID" 2>/dev/null
  for _ in $(seq 25); do kill -0 "$REC_PID" 2>/dev/null || break; sleep 1; done
  REC_PID=""
}
if [ -n "${RECORD_DIR:-}" ]; then
  mkdir -p "$RECORD_DIR"; rm -rf "$RECORD_DIR/bag"; touch "$RECORD_DIR/.start"
  {
    echo "date: $(date -Is)"; echo "git_commit: $(cd "$ARES" && git rev-parse --short HEAD)"; echo "git_dirty_files: $(cd "$ARES" && git status --short | wc -l)"
    echo "baseline: $BASELINE"; echo "px4_params_file: $PX4_PARAMS_FILE"; echo "virtual_sensor_args: ${VS_ARGS:-}"; echo "sim_bridge_args: ${SB_ARGS:-}"
    echo "client_args: $*"
  } > "$RECORD_DIR/run_info.txt"
  cp "$ARES/ros2_ws/src/ares_virtual_sensors/config/virtual_sensors.yaml" "$RECORD_DIR/virtual_sensors.yaml"
  cp "$PX4_PARAMS_FILE" "$RECORD_DIR/px4_params.txt"; cp "$ARES/sim/camera_spec.yaml" "$ARES/sim/rangefinder_spec.yaml" "$RECORD_DIR/"
  mapfile -t REC_TOPICS < <(grep -v '^\s*#' "$ARES/scripts/dataset_topics.txt" | grep -v '^\s*$')
  echo ">>> [6c] Recording ${#REC_TOPICS[@]} topics to $RECORD_DIR/bag (sim time)..."
  start_group "$LOGS/camera_demo_bag.log" ros2 bag record -s mcap --use-sim-time --node-name rosbag2_recorder -o "$RECORD_DIR/bag" --topics "${REC_TOPICS[@]}"
  REC_PID=$LAST_PID
  sleep 4
fi

# ---------- NODES: ares_bridge (talks to PX4) + mission client (talks only to the bridge) ----------
if [ "$#" -eq 0 ]; then
  set -- -p mission:=square -p height:=2.0 -p square_side:=8.0 -p speed:=1.0 -p hover_time:=6.0
fi
echo ">>> [7/7] Starting ares_bridge (arming, offboard, landing) and the mission client: $*"
echo "    Watch the Gazebo window. Ctrl+C = stop the client; the bridge then lands the drone and quits."
start_group "$LOGS/camera_demo_node.log" "$CLIENT_EXE" --ros-args -p use_sim_time:=true "$@"
NODE_PID=$LAST_PID
tail -n +1 -f "$LOGS/camera_demo_node.log" --pid="$NODE_PID" 2>/dev/null | sed -u 's/\x1b\[[0-9;]*m//g' &
TAIL2=$!

# wait for the client to finish (the INT/TERM trap interrupts 'wait', so loop), then for the bridge to land and exit
while kill -0 "$NODE_PID" 2>/dev/null; do
  wait "$NODE_PID" 2>/dev/null
  [ "$FORCE" = "1" ] && break
done
wait "$NODE_PID" 2>/dev/null; RC=$?
echo ">>> Client finished (exit code $RC); the bridge now lands and disarms the drone..."
if [ "${EXIT_AFTER_LAND:-true}" = "false" ]; then sleep 2; kill -INT "$BRIDGE_PID" 2>/dev/null; fi   # persistent-bridge test: client has seen the landing, now stop the bridge
while kill -0 "$BRIDGE_PID" 2>/dev/null; do
  wait "$BRIDGE_PID" 2>/dev/null
  if [ "$FORCE" = "1" ]; then kill -INT "$BRIDGE_PID" 2>/dev/null; kill -INT "$BRIDGE_PID" 2>/dev/null; break; fi
done
wait "$BRIDGE_PID" 2>/dev/null; BRC=$?
[ "$RC" -eq 0 ] && RC=$BRC
sleep 2; stop_recorder
sleep 1; kill "$TAIL1" "$TAIL2" 2>/dev/null
echo ">>> Done (exit code $RC)."
exit "$RC"
