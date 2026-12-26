#!/usr/bin/env bash

# Usage: ./terminal-kitty.sh [--dry-run] <robot IPv4 address>
# Opens the same tmux layout with a pixel graphics camera preview in Kitty.

set -euo pipefail

if ! command -v kitty >/dev/null 2>&1; then
    printf 'Kitty is required. Install it with: sudo apt install kitty\n' >&2
    exit 1
fi

script="$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")/terminal-kitty-layout.sh"
export ROBOT_CAMERA_RENDERER=kitty

if [[ -n "${KITTY_WINDOW_ID:-}" && -t 0 && -t 1 ]]; then
    exec bash "$script" "$@"
fi
exec kitty --title Robotrio bash "$script" "$@"
