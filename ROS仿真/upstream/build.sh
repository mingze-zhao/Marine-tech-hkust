#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
cd /aqua_ws
cmake -S src -B build -G Ninja -DCATKIN_DEVEL_PREFIX=/aqua_ws/devel -DCMAKE_INSTALL_PREFIX=/aqua_ws/install -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELWITHDEBINFO='-O1 -g0 -DNDEBUG' -DCMAKE_CXX_COMPILER=/usr/bin/clang++-10 -DCMAKE_C_COMPILER=/usr/bin/clang-10
cmake --build build --target stereo_dvl2 -j"${AQUA_BUILD_JOBS:-2}"
