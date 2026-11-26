#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
source /aqua_ws/devel/setup.bash
cfg=${1:-/project/upstream/gazebo.yaml}
shift || true
exec /aqua_ws/src/ORB_DVL2/bin/stereo_dvl2 /project/upstream/vocabulary/ORBvoc.txt "$cfg" false "$@"
