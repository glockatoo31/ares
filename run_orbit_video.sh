#!/usr/bin/env bash
# ARES promo clip: take off, circle Parth (the astronaut) with the camera on them, and record the drone's POV to an mp4.
#
#   1. starts scripts/record_pov.py (waits for the mission to start, stops when the drone starts landing);
#   2. runs run_camera_demo.sh with the `orbit` mission (sim + PX4 + camera + bridge; same startup and shutdown as the camera demo).
#
# Usage:  ~/ares/run_orbit_video.sh                          # 1 lap, 5.5 m high, radius 5 m, counter-clockwise -> ~/ares/videos/orbit_<time>.mp4
#         ~/ares/run_orbit_video.sh -p radius:=6.0 -p height:=6.0 -p loops:=2.0 -p direction:=-1.0 -p cruise_speed:=1.0
#         OUT=~/clips/parth.mp4 FPS=60 ~/ares/run_orbit_video.sh
# Orbit parameters (all optional, floats): center_e / center_n (default Parth at 4.8 / 1.4, metres E/N of the takeoff point),
#   radius (5.0, >= 1.5), height (5.5), loops (1), direction (+1 counter-clockwise, -1 clockwise), cruise_speed (1.5 m/s), accel (0.4), hover_time (3 s).
# Env: OUT=<file.mp4>  FPS=30  TAIL=<s of video after landing starts, default 2>  GUI=1 / VIEWERS=1 to open the windows (off by default: they slow the
#   sim and the camera is what gets recorded).  Everything else (USE_GPU, VIO, ...) is passed through to run_camera_demo.sh.
# Notes: the camera is bolted 45 deg nose-down (sim/camera_spec.yaml), so the horizon is not in frame; the default height/radius frame a 1.8 m person.
#        The clip is timed on SIM time, so it plays at real speed even if Gazebo runs slower than real time.
set -u
ARES="$HOME/ares"
OUT="${OUT:-$ARES/videos/orbit_$(date +%Y%m%d_%H%M%S).mp4}"
FPS="${FPS:-30}"; TAIL="${TAIL:-2}"
mkdir -p "$(dirname "$OUT")" "$ARES/logs"
set +u; source /opt/ros/jazzy/setup.bash; set -u

# the recorder gets its own session so Ctrl+C reaches it only through us (it must finish writing the file)
PYTHONNOUSERSITE=1 setsid python3 "$ARES/scripts/record_pov.py" -o "$OUT" --fps "$FPS" --tail "$TAIL" > "$ARES/logs/orbit_video_recorder.log" 2>&1 < /dev/null &
REC=$!
trap ':' INT TERM          # a handler (not ignore): run_camera_demo.sh still gets Ctrl+C and lands the drone

if [ "$#" -eq 0 ]; then set -- -p mission:=orbit; else set -- -p mission:=orbit "$@"; fi
GUI="${GUI:-0}" VIEWERS="${VIEWERS:-0}" "$ARES/run_camera_demo.sh" "$@"
RC=$?

# the recorder stops by itself at LANDING (+TAIL); if it is still running (aborted flight), ask it to close the file
for _ in $(seq 15); do kill -0 "$REC" 2>/dev/null || break; sleep 1; done
kill -INT "$REC" 2>/dev/null
for _ in $(seq 15); do kill -0 "$REC" 2>/dev/null || break; sleep 1; done
echo ">>> Recorder log: $ARES/logs/orbit_video_recorder.log"
tail -n 2 "$ARES/logs/orbit_video_recorder.log" | cut -c1-200
if [ -s "$OUT" ]; then echo ">>> Video: $OUT"; else echo ">>> WARNING: no video was written (see the recorder log)."; RC=${RC:-1}; [ "$RC" -eq 0 ] && RC=1; fi
exit "$RC"
