#!/usr/bin/env bash
# Host-side installation, within an unprivileged ROS build container.
set -euo pipefail
cd "$(dirname "$0")/.."
container=${AQUA_CONTAINER:-aqua-build}
if ! docker container inspect "$container" >/dev/null 2>&1; then
    docker run -d --platform linux/amd64 --name "$container" --mount "type=bind,source=$PWD,target=/project" osrf/ros:noetic-desktop-full sleep infinity >/dev/null
fi
docker start "$container" >/dev/null
docker exec "$container" bash /project/upstream/dependencies.sh
docker exec "$container" bash /project/upstream/prepare.sh
docker exec "$container" bash /project/upstream/build.sh
