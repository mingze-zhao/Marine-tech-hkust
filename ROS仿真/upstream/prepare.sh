#!/usr/bin/env bash
# Inside the two-sensor ROS1 simulation image. Source checkout remains untouched.
set -euo pipefail
ws=/aqua_ws
assets=/project/upstream/downloads
mkdir -p "$ws/src" /tmp/aqua-headers
mkdir -p "$ws/src/ORB_DVL2"
# Two git paths differ only by case. Extract the commit on native Linux.
git -c safe.directory=/project/vendor/AQUA-SLAM -C /project/vendor/AQUA-SLAM archive HEAD | tar -xC "$ws/src/ORB_DVL2"
for pair in waterlinked:waterlinked_a50_ros_driver octomap_msgs:octomap_msgs; do
    name=${pair%%:*}; dest=${pair#*:}
    mkdir -p "$ws/src/$dest"
    tar -xzf "$assets/$name.tar.gz" --strip-components=1 -C "$ws/src/$dest"
done
for name in sophus fmt; do
    mkdir -p "/tmp/aqua-headers/$name"
    tar -xzf "$assets/$name.tar.gz" --strip-components=1 -C "/tmp/aqua-headers/$name"
done
cp -a /tmp/aqua-headers/sophus/sophus /usr/local/include/
cmake -S /tmp/aqua-headers/fmt -B /tmp/aqua-fmt -DFMT_TEST=OFF -DFMT_DOC=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/aqua-fmt --target install -j2
cd "$ws/src/ORB_DVL2"
python3 /project/upstream/compat.py
ln -sfn /opt/ros/noetic/share/catkin/cmake/toplevel.cmake "$ws/src/CMakeLists.txt"
