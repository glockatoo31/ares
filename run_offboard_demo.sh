#!/usr/bin/env bash
# ARES: one command to run the whole offboard demo.
#   starts: PX4 SITL + Gazebo (x500), Micro XRCE-DDS Agent, QGroundControl (if not already open),
#           then the ares_offboard node (arm -> offboard -> takeoff -> hover -> square -> land).
#   Ctrl+C once  : the drone is told to land, then everything is shut down.
#   Ctrl+C twice : shut everything down immediately (no landing).
#
# Usage:  ~/ares/run_offboard_demo.sh                       # default: square, 5 m, 8 m sides
#         ~/ares/run_offboard_demo.sh -p mission:=hover -p height:=3.0 -p hover_time:=8.0
#   (anything you pass is handed to the node as ROS parameters, see SETUP_LOG.md for the list)
# Env options:  USE_GPU=0 (CPU rendering)   HEADLESS=1 (no Gazebo window)   BUSCH=1 (start at Busch Student Center)
# Logs: ~/ares/logs/demo_{sim,agent,qgc,node}.log
#
# NOTE: always starts a FRESH simulator and closes it at the end. Gazebo's GUI leaks memory
# (~6 GB/hour measured), so long-lived sims eventually thrash WSL; see SETUP_LOG.md.
set -u

ARES="$HOME/ares"
LOGS="$ARES/logs"
mkdir -p "$LOGS"

# ---------- environment (works from a bare terminal) ----------
export DISPLAY="${DISPLAY:-:0}"
export WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-0}"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/mnt/wslg/runtime-dir}"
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
set -u

# ---------- pre-flight checks ----------
for tool in MicroXRCEAgent ros2; do
  command -v "$tool" >/dev/null || { echo "ERROR: '$tool' not found (see SETUP_LOG.md)"; exit 1; }
done
OLD=$(pgrep -f -a '^(gz sim|/home/build/ares/PX4-Autopilot/build/px4_sitl_default/bin/px4)|^MicroXRCEAgent' || true)
if [ -n "$OLD" ]; then
  echo "ERROR: an old simulator/agent is still running:"; echo "$OLD" | cut -c1-100
  echo "Stop it first (type 'shutdown' at its pxh> prompt, or: pkill -x px4; pkill -x MicroXRCEAgent; pkill -f '^gz sim')"
  exit 1
fi
AVAIL=$(free -m | awk 'NR==2{print $7}')
if [ "$AVAIL" -lt 3000 ]; then
  echo "WARNING: only ${AVAIL} MiB RAM available; Gazebo may thrash. Consider 'wsl --shutdown' from Windows."
fi
rm -f /tmp/px4_lock-0 /tmp/px4-sock-0

# ---------- process management ----------
PIDS=()          # process-group leaders we started (each via setsid)
NODE_PID=""
BRIDGE_PID=""
STARTED_QGC=0
STOP_REQUESTS=0
CLEANED=0

start_group() {  # start_group <logfile> <command...>  -> sets LAST_PID
  local log="$1"; shift
  setsid "$@" > "$log" 2>&1 < /dev/null &
  LAST_PID=$!
  PIDS+=("$LAST_PID")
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
FORCE=0
trap on_signal INT TERM

cleanup() {
  [ "$CLEANED" = "1" ] && return
  CLEANED=1
  echo ">>> Shutting down simulator, agent and QGC..."
  # Our process groups first (TERM, then KILL after a few seconds)
  for pid in "${PIDS[@]}"; do kill -TERM -- "-$pid" 2>/dev/null; done
  # PX4 starts Gazebo itself, sometimes outside our groups: stop by exact name too
  pkill -x px4 2>/dev/null
  for p in $(pgrep -f '^gz sim' 2>/dev/null); do kill "$p" 2>/dev/null; done
  for _ in 1 2 3 4 5 6 7 8 9 10; do
    pgrep -f '^gz sim' >/dev/null || pgrep -x px4 >/dev/null || pgrep -x MicroXRCEAgent >/dev/null || break
    sleep 1
  done
  for pid in "${PIDS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null; done
  pkill -KILL -x px4 2>/dev/null
  for p in $(pgrep -f '^gz sim' 2>/dev/null); do kill -KILL "$p" 2>/dev/null; done
  pkill -KILL -x MicroXRCEAgent 2>/dev/null
  if [ "$STARTED_QGC" = "1" ]; then
    for p in $(pgrep -f 'appimage_extracted.*/usr/bin/QGroundControl'); do kill "$p" 2>/dev/null; done
    sleep 1
    for p in $(pgrep -f 'appimage_extracted.*/usr/bin/QGroundControl'); do kill -KILL "$p" 2>/dev/null; done
  fi
  rm -f /tmp/px4_lock-0 /tmp/px4-sock-0
  LEFT=$(pgrep -a -f '^gz sim|bin/px4$|^MicroXRCEAgent' || true)
  if [ -n "$LEFT" ]; then echo "WARNING: leftover processes:"; echo "$LEFT" | cut -c1-100; else echo ">>> Clean: nothing left running."; fi
}
trap cleanup EXIT

wait_for() {  # wait_for <seconds> <description> <command...>
  local limit="$1" what="$2"; shift 2
  local i=0
  while ! "$@" >/dev/null 2>&1; do
    sleep 1; i=$((i + 1))
    if [ "$FORCE" = "1" ]; then return 2; fi
    if [ "$i" -ge "$limit" ]; then echo "ERROR: timed out after ${limit}s waiting for: $what"; return 1; fi
  done
  return 0   # (without this the function returns the status of the loop's last test, which is false)
}

# ---------- 1. DDS agent ----------
echo ">>> [1/4] Starting Micro XRCE-DDS Agent (UDP 8888)..."
start_group "$LOGS/demo_agent.log" MicroXRCEAgent udp4 -p 8888

# ---------- 2. QGroundControl (PX4 will not arm without a GCS link) ----------
if pgrep -f 'appimage_extracted.*/usr/bin/QGroundControl' >/dev/null; then
  echo ">>> [2/4] QGroundControl already running; leaving it alone."
else
  echo ">>> [2/4] Starting QGroundControl..."
  ( cd "$ARES/qgc" && APPIMAGE_EXTRACT_AND_RUN=1 setsid ./QGroundControl-x86_64.AppImage \
      > "$LOGS/demo_qgc.log" 2>&1 < /dev/null & )
  STARTED_QGC=1
fi

# ---------- 3. PX4 SITL + Gazebo ----------
echo ">>> [3/4] Starting PX4 SITL + Gazebo x500 (takes ~30-60 s)..."
cd "$ARES/PX4-Autopilot" || exit 1
# stdin is kept open (tail) so the pxh> console does not exit; nothing is typed into it.
start_group "$LOGS/demo_sim.log" bash -c 'tail -f /dev/null | make px4_sitl gz_x500'
wait_for 180 "PX4 'Ready for takeoff' (needs Gazebo + QGC; see $LOGS/demo_sim.log)" \
  grep -q 'Ready for takeoff' "$LOGS/demo_sim.log" || { echo "Last sim log lines:"; tail -n 8 "$LOGS/demo_sim.log" | cut -c1-140; exit 1; }
echo "    PX4 is ready."

wait_for 30 "/fmu topics in ROS 2 (agent connection)" \
  bash -c 'ros2 topic list 2>/dev/null | grep -q "/fmu/out/vehicle_status_v1"' || exit 1
echo "    ROS 2 sees PX4's /fmu topics."

# ---------- NODES: ares_bridge (talks to PX4) + mission client (talks only to the bridge) ----------
if [ "$#" -eq 0 ]; then
  set -- -p mission:=square -p height:=5.0 -p square_side:=8.0 -p speed:=1.0 -p hover_time:=10.0
fi
echo ">>> [4/4] Starting ares_bridge (arming, offboard, landing) and the mission client: $*"
echo "    Watch the Gazebo window. Ctrl+C = stop the client; the bridge then lands the drone and quits."
# Run the executables directly (not via `ros2 run`): we must signal and wait on the REAL processes.
BRIDGE_EXE="$ARES/ros2_ws/install/ares_bridge/lib/ares_bridge/ares_bridge"
CLIENT_EXE="$ARES/ros2_ws/install/ares_offboard/lib/ares_offboard/square_client"
for f in "$BRIDGE_EXE" "$CLIENT_EXE"; do
  [ -x "$f" ] || { echo "ERROR: $f not found; build with: cd ~/ares/ros2_ws && colcon build (SETUP_LOG.md, ares_bridge)"; exit 1; }
done
NODE_GROUP=1   # keep the bridge/client as waitable children
start_group "$LOGS/demo_bridge.log" "$BRIDGE_EXE" --ros-args -p exit_after_land:=true
BRIDGE_PID=$LAST_PID
sleep 2
start_group "$LOGS/demo_node.log" "$CLIENT_EXE" --ros-args "$@"
NODE_PID=$LAST_PID
tail -n +1 -f "$LOGS/demo_bridge.log" --pid="$BRIDGE_PID" 2>/dev/null | sed -u 's/\x1b\[[0-9;]*m//g' &
TAIL1=$!
tail -n +1 -f "$LOGS/demo_node.log" --pid="$NODE_PID" 2>/dev/null | sed -u 's/\x1b\[[0-9;]*m//g' &
TAIL2=$!

# wait for the client to finish (the INT/TERM trap interrupts 'wait', so loop), then for the bridge to land and exit
while kill -0 "$NODE_PID" 2>/dev/null; do
  wait "$NODE_PID" 2>/dev/null
  [ "$FORCE" = "1" ] && break
done
wait "$NODE_PID" 2>/dev/null; RC=$?
echo ">>> Client finished (exit code $RC); the bridge now lands and disarms the drone..."
while kill -0 "$BRIDGE_PID" 2>/dev/null; do
  wait "$BRIDGE_PID" 2>/dev/null
  if [ "$FORCE" = "1" ]; then kill -INT "$BRIDGE_PID" 2>/dev/null; kill -INT "$BRIDGE_PID" 2>/dev/null; break; fi
done
wait "$BRIDGE_PID" 2>/dev/null; BRC=$?
[ "$RC" -eq 0 ] && RC=$BRC
sleep 1; kill "$TAIL1" "$TAIL2" 2>/dev/null
echo ">>> Done (exit code $RC)."
exit "$RC"
