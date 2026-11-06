#!/usr/bin/env bash
# ARES: start our Gazebo world (from ~/ares/sim/worlds) and attach PX4 SITL to it. PX4 tree untouched.
#   MODEL=x500 (default, stock)  |  MODEL=ares_x500 (ours, Task B)     WORLD=ares_mars (default)
#   HEADLESS=1: no Gazebo GUI    USE_GPU=0: CPU rendering
# How: PX4's px4-rc.gzsim reuses an already-running world ("gazebo already running world: ...") and spawns
# $PX4_GZ_MODELS/<model>/model.sdf into it. So we start `gz sim` ourselves with our resource path first.
set -u
MODEL="${MODEL:-x500}"; WORLD="${WORLD:-ares_mars}"
ARES_SIM="$HOME/ares/sim"; PX4_DIR="$HOME/ares/PX4-Autopilot"; LOGS="$HOME/ares/logs"; mkdir -p "$LOGS"
export DISPLAY="${DISPLAY:-:0}" WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-0}" XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/mnt/wslg/runtime-dir}"
[ "${USE_GPU:-1}" = "1" ] && export GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
[ "$MODEL" = "x500" ] || export ARES_MODELS=1
python3 - <<'PY' || true
import os,subprocess,sys
t=os.path.expanduser("~/ares/sim/models/ares_mars_ground/materials/textures/mars_albedo.png")
if not os.path.exists(t): subprocess.run([sys.executable, os.path.expanduser("~/ares/sim/tools/make_mars_textures.py")])
if not os.path.exists(os.path.expanduser("~/ares/sim/models/ares_mars_terrain/meshes/terrain_collision.obj")): subprocess.run([sys.executable, os.path.expanduser("~/ares/sim/tools/make_mars_terrain.py")])
PY
set +u; . "$ARES_SIM/ares_env.sh"; set -u
export GZ_IP=127.0.0.1
if pgrep -f '^gz sim|build/px4_sitl_default/bin/px4' >/dev/null; then echo "ERROR: simulator already running"; exit 1; fi
rm -f /tmp/px4_lock-0 /tmp/px4-sock-0
cleanup() { pkill -x px4 2>/dev/null; pkill -f '^gz sim' 2>/dev/null; }
trap cleanup EXIT
setsid gz sim -r -s --verbose=1 "$ARES_SIM/worlds/$WORLD.sdf" > "$LOGS/ares_gz_server.log" 2>&1 &
for i in $(seq 40); do gz topic -l 2>/dev/null | grep -q "^/world/$WORLD/clock" && break; sleep 1; done
[ -z "${HEADLESS:-}" ] && { setsid gz sim -g > "$LOGS/ares_gz_gui.log" 2>&1 & }
cd "$PX4_DIR/build/px4_sitl_default/src/modules/simulation/gz_bridge" || exit 1
PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL="gz_$MODEL" "$PX4_DIR/build/px4_sitl_default/bin/px4"
