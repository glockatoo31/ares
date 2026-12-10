#!/usr/bin/env bash
# Types a PX4 parameter file into PX4's shell (stdin), one line at a time.
# Why not plain `cat`: `ekf2 stop` followed at once by `ekf2 start` fails with
#   ERROR [px4_work_queue] wq:INS0 not available / init failed
# and EKF2 then stays dead ("Preflight Fail: ekf2 missing data" forever). Found 2026-11-10. The work queue needs a moment to be released.
# Usage: px4_param_feed.sh <params_file>
while IFS= read -r line; do
  echo "$line"
  case "$line" in
    "ekf2 stop"*) sleep 3 ;;
    "ekf2 start"*) sleep 1 ;;
  esac
done < "$1"
