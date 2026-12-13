#!/usr/bin/env bash
set -euo pipefail

world=/robotrio/scene/scene.world
if [[ "${HEADLESS:-false}" == true || "${HEADLESS:-false}" == 1 ]]; then
    gz sim -r -s "$world" &
else
    gz sim -r "$world" &
fi
gazebo_pid=$!

python3 /robotrio/ros/joint_receiver.py &
receiver_pid=$!

cleanup() {
    trap - EXIT
    kill "$gazebo_pid" "$receiver_pid" 2>/dev/null || true
    wait "$gazebo_pid" "$receiver_pid" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

set +e
wait -n "$gazebo_pid" "$receiver_pid"
status=$?
set -e
exit "$status"
