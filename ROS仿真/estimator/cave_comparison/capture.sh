#!/usr/bin/env bash
# Inside the course Docker image; mount ROS project at /sim and writable result path at /out.
set -eo pipefail
source /opt/ros/noetic/setup.bash
export DISPLAY=:97 ROS_MASTER_URI=http://127.0.0.1:11311 ROS_HOSTNAME=127.0.0.1
export SURVEY_BUILD_DIR=/work/cave-evaluation SURVEY_SITE=cave DVL_SCENARIO=nominal GAZEBO_WATER=clear
export LP_NUM_THREADS=2 LIBGL_ALWAYS_SOFTWARE=1 GAZEBO_MODEL_DATABASE_URI=''
Xvfb :97 -screen 0 800x600x24 >/tmp/cave-xvfb.log 2>&1 &
roscore >/tmp/cave-master.log 2>&1 &
for i in $(seq 100); do rosparam list >/dev/null 2>&1 && break; sleep .15; done
bash /sim/gazebo/start.sh --pause >/tmp/cave-gz.log 2>&1 &
gzpid=$!
python3 /sim/estimator/capture_nominal.py /out/cave_nominal.bag --duration 98 --observer >/tmp/cave-bag.log 2>&1
cp "$SURVEY_BUILD_DIR"/cave_{footprint.csv,survey_stations.json} /out/
kill -INT "$gzpid" || true
