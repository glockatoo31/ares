#!/usr/bin/env bash
# ARES promo clip: an emergency call comes in (Parth starts convulsing), the drone takes off from the base, picks up a medpack from the depot,
# flies it to Parth, lowers it and releases it, and returns to the base. Records TWO videos: the drone's own POV and a chase camera.
#
# Usage:  ~/ares/run_delivery_video.sh                      # -> ~/ares/videos/delivery_pov_<time>.mp4 and delivery_chase_<time>.mp4
#         ~/ares/run_delivery_video.sh -p cruise_speed:=2.0 -p height:=4.0      # extra -p name:=value go to the mission client
#         OUT=~/clips/run1 ~/ares/run_delivery_video.sh    # -> ~/clips/run1_pov.mp4, ~/clips/run1_chase.mp4
# Env: OUT=<prefix>  FPS=30 (output frame rate, sim time)  TAIL=3 (s of video after landing starts)  GUI=1 / VIEWERS=1 to open windows (off by default)
#      USE_GPU=1 (default, NVIDIA through D3D12); everything else is passed through to run_camera_demo.sh.
# The cameras render slowly (~10 fps of sim time on this PC); the videos are paced on SIM time so they play at real speed, just with repeated frames.
# Helpers (see SETUP_LOG.md "Delivery video"): sim/tools/delivery_support.sh = chase-camera bridge + sim/tools/payload_actor.py (pickup, release, Parth).
set -u
ARES="$HOME/ares"
STAMP="$(date +%Y%m%d_%H%M%S)"
OUT="${OUT:-$ARES/videos/delivery_$STAMP}"
FPS="${FPS:-30}"; TAIL="${TAIL:-3}"
mkdir -p "$(dirname "$OUT")" "$ARES/logs"
set +u; source /opt/ros/jazzy/setup.bash; set -u

PYTHONNOUSERSITE=1 setsid python3 "$ARES/scripts/record_pov.py" -o "${OUT}_pov.mp4" --fps "$FPS" --tail "$TAIL" > "$ARES/logs/delivery_rec_pov.log" 2>&1 < /dev/null &
REC1=$!
PYTHONNOUSERSITE=1 setsid python3 "$ARES/scripts/record_pov.py" -o "${OUT}_chase.mp4" --topic /chase/image_raw --fps "$FPS" --tail "$TAIL" > "$ARES/logs/delivery_rec_chase.log" 2>&1 < /dev/null &
REC2=$!
trap ':' INT TERM          # a handler (not ignore): run_camera_demo.sh still gets Ctrl+C and lands the drone

GUI="${GUI:-0}" VIEWERS="${VIEWERS:-0}" EXTRA_CMD="$ARES/sim/tools/delivery_support.sh" "$ARES/run_camera_demo.sh" -p mission:=delivery "$@"
RC=$?

for _ in $(seq 20); do kill -0 "$REC1" 2>/dev/null || kill -0 "$REC2" 2>/dev/null || break; sleep 1; done
kill -INT "$REC1" "$REC2" 2>/dev/null
for _ in $(seq 20); do kill -0 "$REC1" 2>/dev/null || kill -0 "$REC2" 2>/dev/null || break; sleep 1; done
for f in "${OUT}_pov.mp4" "${OUT}_chase.mp4"; do
  if [ -s "$f" ]; then echo ">>> Video: $f"; else echo ">>> WARNING: no video written: $f (see $ARES/logs/delivery_rec_*.log)"; [ "$RC" -eq 0 ] && RC=1; fi
done
echo ">>> Actor log (pickup/release events): grep payload_actor $ARES/logs/camera_demo_extra.log"
exit "$RC"
