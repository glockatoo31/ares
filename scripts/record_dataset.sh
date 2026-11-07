#!/usr/bin/env bash
# Fly one estimation profile with recording on, then export one .npz.
#   scripts/record_dataset.sh <hover|square|figure8|steps|out_and_back|all> [perfect|noisy|both]
# Output: ~/ares/datasets/<profile>_<mode>.npz  and raw data in ~/ares/datasets/raw/<profile>_<mode>/ (bag, flight.ulg, configs).
# Uses run_camera_demo.sh with CAMERA=0 (no image bridging), no GUI/viewers, BASELINE=mars, virtual sensors in the chosen mode.
set -u
ARES="$HOME/ares"; PROFILE="${1:?profile}"; MODES="${2:-both}"
[ "$PROFILE" = "all" ] && PROFILE="hover square figure8 steps out_and_back"
[ "$MODES" = "both" ] && MODES="noisy perfect"
mkdir -p "$ARES/datasets/raw"
set +u; source /opt/ros/jazzy/setup.bash; source "$ARES/ros2_ws/install/setup.bash"; set -u
RC_ALL=0
for p in $PROFILE; do
  for m in $MODES; do
    RUN="$ARES/datasets/raw/${p}_${m}"
    echo "=============== $p / $m ==============="
    if [ "$m" = "perfect" ]; then VSA="perfect:=true"; PF="$ARES/sim/px4_params_mars_perfect.txt"; else VSA=""; PF="$ARES/sim/px4_params_mars.txt"; fi
    CAMERA=0 VIEWERS=0 GUI=0 BASELINE=mars PX4_PARAMS_FILE="$PF" RECORD_DIR="$RUN" VS_ARGS="$VSA" SB_ARGS="$VSA" \
      "$ARES/run_camera_demo.sh" -p "mission:=est_$p" > "$ARES/logs/dataset_${p}_${m}.log" 2>&1
    RC=$?
    grep -E "Done \(exit|ERROR|ulog saved|WARNING" "$ARES/logs/dataset_${p}_${m}.log" | cut -c1-140
    if [ "$RC" -ne 0 ] || [ ! -d "$RUN/bag" ]; then echo "FAILED: $p/$m (exit $RC), see logs/dataset_${p}_${m}.log"; RC_ALL=1; continue; fi
    python3 "$ARES/scripts/export_npz.py" "$RUN" "$ARES/datasets/${p}_${m}.npz" || { echo "EXPORT FAILED: $p/$m"; RC_ALL=1; }
  done
done
exit "$RC_ALL"
