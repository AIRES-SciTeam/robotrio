#!/usr/bin/env bash
set -euo pipefail

case "${1:-normal}" in
    normal)
        mode=normal
        model_name=xgo-lite3
        world_name=scene.world
        ;;
    static)
        mode=static
        model_name=xgo-lite3-static
        world_name=scene-static.world
        ;;
    *)
        printf 'Usage: %s [normal|static]\n' "$0" >&2
        exit 2
        ;;
esac
runtime_dir=$(mktemp -d "${TMPDIR:-/tmp}/robotrio-traction.XXXXXX")
cleanup() {
    trap - EXIT
    if [[ -n "${gazebo_pid:-}" ]]; then
        kill "$gazebo_pid" 2>/dev/null || true
        wait "$gazebo_pid" 2>/dev/null || true
    fi
    if [[ -n "${receiver_pid:-}" ]]; then
        kill "$receiver_pid" 2>/dev/null || true
        wait "$receiver_pid" 2>/dev/null || true
    fi
    rm -r -- "$runtime_dir"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

python3 /robotrio/prepare_traction.py "$mode" "$runtime_dir"
world="$runtime_dir/scene/$world_name"
model_sdf="$runtime_dir/models/$model_name/model.sdf"
export GZ_SIM_RESOURCE_PATH="$runtime_dir/models:${GZ_SIM_RESOURCE_PATH:-}"
if [[ "${HEADLESS:-false}" == true || "${HEADLESS:-false}" == 1 ]]; then
    gz sim -r -s "$world" &
else
    gz sim -r "$world" &
fi
gazebo_pid=$!

python3 /robotrio/ros/joint_receiver.py --ros-args -p "model_sdf:=$model_sdf" &
receiver_pid=$!

set +e
wait -n "$gazebo_pid" "$receiver_pid"
status=$?
set -e
exit "$status"
