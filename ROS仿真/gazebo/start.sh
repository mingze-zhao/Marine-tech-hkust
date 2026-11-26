#!/usr/bin/env bash
set -e -o pipefail
source /usr/share/gazebo/setup.sh
source /opt/ros/noetic/setup.bash
src="$(cd "$(dirname "$0")" && pwd)"
out="${SURVEY_BUILD_DIR:-/work/isdn_gazebo}"
mkdir -p "$out/build"
cmake -S "$src" -B "$out/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$out/build" -j2
if [ "${SURVEY_SITE:-herkules}" = cannon ]; then
  python3 "$src/cannon_world.py" "$out"
elif [ "${SURVEY_SITE:-herkules}" = cave ]; then
  python3 "$src/cave_world.py" "$out"
else
  python3 "$src/generate_world.py" "$out"
fi
export GAZEBO_PLUGIN_PATH="$out/build:${GAZEBO_PLUGIN_PATH:-}"
export GAZEBO_RESOURCE_PATH="$out:${GAZEBO_RESOURCE_PATH:-/usr/share/gazebo-11}"
export GAZEBO_MODEL_DATABASE_URI=
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
rosparam set /use_sim_time true
exec gzserver --verbose -s libgazebo_ros_api_plugin.so "$out/survey.world" "$@"
