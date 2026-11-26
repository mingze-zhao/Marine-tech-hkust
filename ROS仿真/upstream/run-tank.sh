#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
source /aqua_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:11321 ROS_HOSTNAME=localhost OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
out=${AQUA_RESULT_DIR:-/project/upstream/tank_run}
mkdir -p "$out"
roscore -p 11321 > "$out/master.log" 2>&1 & master=$!
pids=("$master")
finish() { for ((i=${#pids[@]}-1;i>=0;i--)); do kill "${pids[i]}" 2>/dev/null || true; done; }
trap finish EXIT
for k in {1..60}; do if rosparam list >/dev/null 2>&1; then break; fi; sleep .4; done
rosparam set use_sim_time true
mkdir -p /tmp/aqua_tank_work && cd /tmp/aqua_tank_work
python3 /project/upstream/collect_poses.py /AQUA_SLAM/camera_pose "$out/poses.csv" > "$out/collect.log" 2>&1 & pids+=($!)
python3 /project/upstream/collect_poses.py /apriltag_slam/GT "$out/ground_truth.csv" >> "$out/collect.log" 2>&1 & pids+=($!)
# This calibration matches all the intrinsics/extrinsics in short_test.yaml.
bash /project/upstream/launch-node.sh /aqua_ws/src/ORB_DVL2/data/underwater_orbslam3_blue_gx5_short.yaml __name:=aqua_native > "$out/node.log" 2>&1 & node=$!
pids+=("$node")
for k in {1..240}; do
    kill -0 "$node"
    if rosnode info /aqua_native > "$out/node_topics.txt" 2>/dev/null && grep -q '/camera/left/image_dehazed/compressed' "$out/node_topics.txt"; then break; fi
    sleep .5
done
rosnode info /aqua_native > "$out/node_topics.txt"
rosbag play --clock -r "${AQUA_BAG_RATE:-0.20}" /project/data/tank/short_test.bag > "$out/play.log" 2>&1
# The amd64 node may process buffered frames after rosbag finishes. Wait for sustained quiescence.
last=0; quiet=0
for k in {1..180}; do
    kill -0 "$node" || break
    rows=$(wc -l < "$out/poses.csv")
    if ((rows > last)); then quiet=0; last=$rows; else quiet=$((quiet+1)); fi
    if ((quiet>=30 && rows>1)); then break; fi
    sleep 1
done
wc -l "$out/poses.csv" "$out/ground_truth.csv"
test "$(wc -l < "$out/poses.csv")" -gt 1
