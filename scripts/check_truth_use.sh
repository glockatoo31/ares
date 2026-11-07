#!/usr/bin/env bash
# Lists every ROS node that SUBSCRIBES to the simulator's ground truth (/sim/ground_truth/*) and fails if one is not on the allowlist.
# Rule (CLAUDE.md): ground truth may be used only by sensor emulators (ares_virtual_sensors) and evaluation/recording tools,
# never by flight code (bridge, estimator, controller, mission client).
#   Usage: scripts/check_truth_use.sh [topic ...]     (default: every topic under /sim/ground_truth/)
#   Exit : 0 = only allowed subscribers, 1 = a forbidden subscriber found, 2 = could not query the ROS graph.
# Allowlist = node names (regex, matched against the full name without the leading slash). Edit here, deliberately.
ALLOW_REGEX='^(ares_virtual_sensors(_.*)?|ares_vs_.*|virtual_[a-z_]+|ares_eval(_.*)?|ares_record(er)?(_.*)?|rosbag2_recorder|ares_truth_check)$'
set +u; source /opt/ros/jazzy/setup.bash 2>/dev/null; [ -f "$HOME/ares/ros2_ws/install/setup.bash" ] && source "$HOME/ares/ros2_ws/install/setup.bash"; set -u
if [ "$#" -gt 0 ]; then TOPICS=("$@"); else
  mapfile -t TOPICS < <(ros2 topic list 2>/dev/null | grep '^/sim/ground_truth/')
fi
if [ "${#TOPICS[@]}" -eq 0 ]; then echo "check_truth_use: no /sim/ground_truth/* topics in the ROS graph (is the sim + bridge running?)"; exit 2; fi
BAD=0
for t in "${TOPICS[@]}"; do
  INFO=$(ros2 topic info "$t" --verbose 2>/dev/null) || { echo "check_truth_use: cannot query $t"; exit 2; }
  # one "Node name / Node namespace" pair per endpoint, grouped by "Subscription count" section
  SUBS=$(printf '%s\n' "$INFO" | awk '
    /^Publisher count/ {mode="pub"} /^Subscription count/ {mode="sub"}
    mode=="sub" && /^Node name:/ {n=$3} mode=="sub" && /^Node namespace:/ {ns=$3; sub(/\/$/,"",ns); print ns "/" n}')
  echo "$t"
  if [ -z "$SUBS" ]; then echo "    (no subscribers)"; continue; fi
  while IFS= read -r full; do
    name="${full#/}"
    if [[ "$name" =~ $ALLOW_REGEX ]]; then echo "    OK        $full"; else echo "    FORBIDDEN $full"; BAD=1; fi
  done <<< "$SUBS"
done
if [ "$BAD" -eq 1 ]; then echo "check_truth_use: FAIL - ground truth is read by a node outside ares_virtual_sensors / evaluation tools"; exit 1; fi
echo "check_truth_use: PASS"
