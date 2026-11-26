#!/bin/bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
mkdir -p /work/ros
display_file=$(mktemp /tmp/survey-display.XXXXXX)
Xvfb -displayfd 3 -screen 0 1280x720x24 -nolisten tcp 3>"$display_file" >/tmp/xvfb.log 2>&1 &
xpid=$!
for _ in {1..100}; do
  [[ -s "$display_file" ]] && break
  kill -0 "$xpid" || { cat /tmp/xvfb.log >&2; exit 1; }
  sleep .1
done
[[ -s "$display_file" ]] || { echo 'Gazebo display startup timed out' >&2; exit 1; }
export DISPLAY=":$(cat "$display_file")"
roscore >/tmp/roscore.log 2>&1 &
for _ in {1..100}; do rosparam list >/dev/null 2>&1 && break; sleep .2; done
rosparam set /use_sim_time true
python3 /sim/live/view.py &
python3 /sim/estimator/course_estimator.py &
exec bash /sim/gazebo/start.sh
