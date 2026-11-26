#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
source /aqua_ws/devel/setup.bash
export ROS_MASTER_URI=http://sim:11311 ROS_HOSTNAME=aqua-build OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out=${AQUA_RESULT_DIR:-/project/upstream/gazebo_run}
mkdir -p "$out" /tmp/aqua_gazebo_work && cd /tmp/aqua_gazebo_work
python3 /project/upstream/beam_bridge.py > "$out/bridge.log" 2>&1 & bridge=$!
python3 /project/upstream/collect_poses.py /AQUA_SLAM/camera_pose "$out/poses.csv" > "$out/collect.log" 2>&1 & collector=$!
python3 /project/upstream/collect_poses.py /ground_truth/odom "$out/ground_truth.csv" > "$out/gt.log" 2>&1 & truth=$!
trap 'kill "$bridge" "$collector" "$truth" 2>/dev/null || true' EXIT
bash /project/upstream/launch-node.sh /project/upstream/gazebo.yaml __name:=aqua_native > "$out/node.log" 2>&1
