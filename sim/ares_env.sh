# ARES Gazebo environment. Source this (do not execute). Does NOT modify the PX4 tree.
# Mechanism (PX4 v1.17 docs, "Adding New Worlds and Models" info box): files on GZ_SIM_RESOURCE_PATH are found by
# Gazebo without being in PX4's directories. PX4's own gz_env.sh (a build artifact) is sourced first so the
# server config / plugin paths are right, then our dirs are put FIRST on the resource path.
ARES_SIM="${ARES_SIM:-$HOME/ares/sim}"
PX4_DIR="${PX4_DIR:-$HOME/ares/PX4-Autopilot}"
. "$PX4_DIR/build/px4_sitl_default/rootfs/gz_env.sh"
# PX4_GZ_MODELS is what px4-rc.gzsim uses to build file://$PX4_GZ_MODELS/<model>/model.sdf when it spawns a model.
# Default = stock models; Task B+ sets ARES_MODELS=1 to spawn from ours.
if [ "${ARES_MODELS:-0}" = "1" ]; then export PX4_GZ_MODELS="$ARES_SIM/models"; fi
export GZ_SIM_RESOURCE_PATH="$ARES_SIM/models:$ARES_SIM/worlds:$GZ_SIM_RESOURCE_PATH"
