#!/usr/bin/env bash
# Run after generating the 36 stereo observation files with vision.py.
# Execute inside the course ROS Noetic container with the project mounted.
set -eo pipefail
source /opt/ros/noetic/setup.bash
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
work="$(mktemp -d)"
printf 'Partial scores and logs: %s\n' "$work"
pids=()
for scene in wreck cave; do
    for stage in base visual; do
        python3 -u fusion.py --scene "$scene" --stage "$stage" --scratch "$work" > "$work/${scene}_${stage}.log" 2>&1 &
        pids+=("$!")
    done
done
result=0
for pid in "${pids[@]}"; do
    wait "$pid" || result=1
done
if [[ "$result" != 0 ]]; then
    tail -n 10 "$work"/*.log
    exit 1
fi
python3 fusion.py --stage merge --scratch "$work"
python3 verify_fusion.py
