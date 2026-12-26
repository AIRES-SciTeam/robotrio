#!/usr/bin/env bash

# Internal tmux layout used by terminal-kitty.sh.
# Optional: ROBOT_HOST_SOURCE=/path/to/activate ./terminal-kitty.sh 10.42.0.1

set -euo pipefail

usage() {
    printf 'Usage: %s [--dry-run] <robot IPv4 address>\n' "$0" >&2
    exit 2
}

check_path() {
    if [[ $# != 1 || -z "$1" || "$1" == /* || "$1" == -* || "$1" == *:* || "$1" == *..* ]]; then
        printf 'Use a path inside dog without .. (for example: push src or pull .).\n' >&2
        return 2
    fi
    [[ "$1" == . ]] && return 0
    local path="${1%/}"
    case "$path" in
        .host|.host/*|.remote|.remote/*)
            printf 'The .host and .remote folders are excluded from synchronization.\n' >&2
            return 2
            ;;
    esac
    local segment
    local -a segments
    IFS=/ read -r -a segments <<< "$path"
    for segment in "${segments[@]}"; do
        if [[ -z "$segment" || "$segment" == . || "$segment" == .. ]]; then
            printf 'Path must stay inside dog and must not be its root.\n' >&2
            return 2
        fi
    done
    local name="$path"
    case "${name##*/}" in
        terminal.sh|terminal-main.sh|terminal-docker.sh)
            printf 'Terminal startup files are excluded from synchronization.\n' >&2
            return 2
            ;;
    esac
}

check_local_boundary() {
    local resolved
    resolved="$(realpath -m -- "$1")" || return
    case "$resolved" in
        "$ROBOT_LOCAL_BASE"|"$ROBOT_LOCAL_BASE"/*) ;;
        *) printf 'Local path escapes dog: %s\n' "$1" >&2; return 2 ;;
    esac
}

remote_kind() {
    local remote_root_q remote_path_q remote_check
    printf -v remote_root_q '%q' "$ROBOT_REMOTE_BASE"
    printf -v remote_path_q '%q' "$1"
    remote_check="root=$remote_root_q; path=$remote_path_q; resolved_root=\$(realpath -m -- \"\$root\") || exit 90; [ \"\$resolved_root\" = \"\$root\" ] || exit 90; resolved=\$(realpath -m -- \"\$path\") || exit 90; case \"\$resolved\" in \"\$root\"|\"\$root\"/*) ;; *) exit 90 ;; esac; if test -d \"\$path\"; then printf directory; elif test -f \"\$path\"; then printf file; fi"
    ssh -o StrictHostKeyChecking=accept-new "${ROBOT_USER}@${ROBOT_IP}" "$remote_check"
}

show_command() {
    printf 'Dry run: '
    printf '%q ' "$@"
    printf '\n'
}

sync_transfer() {
    local direction="$1"
    shift
    local folder="" rebase=0 arg
    for arg in "$@"; do
        if [[ "$arg" == --rebase && "$rebase" == 0 ]]; then
            rebase=1
        elif [[ -z "$folder" && "$arg" != --* ]]; then
            folder="$arg"
        else
            printf 'Usage: %s [--rebase] <file-or-folder>\n' "$direction" >&2
            return 2
        fi
    done
    check_path "$folder" || return
    folder="${folder%/}"

    local local_path remote_path
    if [[ "$folder" == . ]]; then
        local_path="$ROBOT_LOCAL_BASE"
        remote_path="$ROBOT_REMOTE_BASE"
    else
        local_path="$ROBOT_LOCAL_BASE/$folder"
        remote_path="$ROBOT_REMOTE_BASE/$folder"
    fi
    check_local_boundary "$local_path" || return

    local kind="" local_kind=""
    if [[ -d "$local_path" ]]; then
        local_kind=directory
    elif [[ -f "$local_path" || -L "$local_path" ]]; then
        local_kind=file
    fi
    if [[ "${ROBOT_DRY_RUN:-0}" != 1 ]]; then
        kind="$(remote_kind "$remote_path")" || {
            printf 'Remote path is outside ~/robotrio or cannot be checked: %s\n' "$remote_path" >&2
            return 2
        }
        if [[ "$direction" == pull && -z "$kind" ]]; then
            printf 'Remote file or folder does not exist: %s\n' "$remote_path" >&2
            return 2
        fi
        if [[ -n "$kind" && "$kind" != file && "$kind" != directory ]]; then
            printf 'Unexpected remote path type: %s\n' "$remote_path" >&2
            return 2
        fi
        if [[ -n "$local_kind" && -n "$kind" && "$local_kind" != "$kind" ]]; then
            printf 'Local %s conflicts with remote %s: %s\n' "$local_kind" "$kind" "$folder" >&2
            return 2
        fi
        [[ -n "$kind" ]] || kind="$local_kind"
    elif [[ -n "$local_kind" ]]; then
        kind="$local_kind"
    elif [[ "$direction" == push ]]; then
        printf 'Local file or folder does not exist: %s\n' "$local_path" >&2
        return 2
    else
        printf 'Dry run: unknown remote type; assuming a folder.\n'
        kind=directory
    fi
    if [[ "$direction" == push && -z "$local_kind" ]]; then
        printf 'Local file or folder does not exist: %s\n' "$local_path" >&2
        return 2
    fi

    local -a options=(-av --protect-args)
    [[ "$direction" == push ]] && options+=(--mkpath)
    if [[ "$rebase" == 1 ]]; then
        [[ "$kind" == directory ]] && options+=(--delete)
        options+=(--ignore-times)
    fi
    options+=(
        --exclude=/.host/
        --exclude=/.remote/
        --exclude=terminal.sh
        --exclude=terminal-main.sh
        --exclude=terminal-docker.sh
        -e 'ssh -o StrictHostKeyChecking=accept-new'
    )

    local suffix=""
    [[ "$kind" == directory ]] && suffix=/
    local source destination
    if [[ "$direction" == pull ]]; then
        source="${ROBOT_USER}@${ROBOT_IP}:${remote_path}${suffix}"
        destination="${local_path}${suffix}"
    else
        source="${local_path}${suffix}"
        destination="${ROBOT_USER}@${ROBOT_IP}:${remote_path}${suffix}"
    fi

    if [[ "${ROBOT_DRY_RUN:-0}" == 1 ]]; then
        show_command rsync "${options[@]}" "$source" "$destination"
        return
    fi
    if [[ "$direction" == pull ]]; then
        if [[ "$kind" == directory ]]; then
            mkdir -p -- "$local_path"
        else
            mkdir -p -- "$(dirname -- "$local_path")"
        fi
    fi
    rsync "${options[@]}" "$source" "$destination"
}

pull() { sync_transfer pull "$@"; }
push() { sync_transfer push "$@"; }

if [[ "${1:-}" == --ssh ]]; then
    [[ $# == 2 && ( "$2" == main || "$2" == docker ) ]] || usage
    hook="$(dirname -- "${BASH_SOURCE[0]}")/terminal-$2.sh"
    remote_commands=$'source ~/.bashrc\n'"$(cat -- "$hook")"
    printf -v quoted_commands '%q' "$remote_commands"
    printf -v quoted_remote_command '%q' "exec bash --rcfile /dev/fd/3 -i 3<<<$quoted_commands"
    if [[ "${ROBOT_DRY_RUN:-0}" == 1 ]]; then
        show_command ssh -tt -o StrictHostKeyChecking=accept-new \
            "${ROBOT_USER}@${ROBOT_IP}" "bash -c $quoted_remote_command"
    elif ! ssh -tt -o StrictHostKeyChecking=accept-new \
        "${ROBOT_USER}@${ROBOT_IP}" "bash -c $quoted_remote_command"; then
        printf '\nSSH connection ended. Local shell is open in this pane.\n' >&2
    fi
    exec bash -i
fi

if [[ "${1:-}" == --local ]]; then
    if [[ -n "${ROBOT_HOST_SOURCE:-}" ]]; then
        if [[ ! -f "$ROBOT_HOST_SOURCE" ]]; then
            printf 'Source file not found: %s\n' "$ROBOT_HOST_SOURCE" >&2
        else
            # shellcheck disable=SC1090
            source "$ROBOT_HOST_SOURCE"
        fi
    fi
    cd -- "$ROBOT_LOCAL_BASE"
    export -f pull push sync_transfer check_path check_local_boundary remote_kind show_command
    printf 'Local folder: %s\n' "$PWD"
    printf 'Robot: %s@%s\n' "$ROBOT_USER" "$ROBOT_IP"
    printf 'Remote folder: %s\n' "$ROBOT_REMOTE_BASE"
    if [[ "${ROBOT_DRY_RUN:-0}" == 1 ]]; then
        printf 'Dry run: connections and file transfers are disabled.\n'
    fi
    printf 'Commands: pull/push [--rebase] <file-or-folder>\n'
    printf 'Switch panes: click a pane, Ctrl+Tab (next), Ctrl+Shift+Tab (previous).\n'
    printf 'Scroll pane history with the mouse wheel, or press Ctrl+B then [.\n'
    exec bash -i
fi

if [[ "${1:-}" == --camera ]]; then
    if [[ "${ROBOT_DRY_RUN:-0}" == 1 ]]; then
        printf 'Camera preview: dry run\n'
        exec bash -i
    fi
    camera_python="$ROBOT_LOCAL_BASE/.host/venv/bin/python"
    [[ -x "$camera_python" ]] || camera_python=python3
    exec "$camera_python" "$ROBOT_LOCAL_BASE/.host/camera_view.py"
fi

if [[ "${1:-}" == --layout ]]; then
    [[ $# == 4 ]] || usage
    tmux_socket="$2"
    camera_pane="$3"
    sync_pane="$4"
    tmux -L "$tmux_socket" resize-pane -t "$sync_pane" -y 20% || true
    tmux -L "$tmux_socket" resize-pane -t "$camera_pane" -y 35% || true
    read -r window_width camera_height < <(
        tmux -L "$tmux_socket" display-message -p -t "$camera_pane" '#{window_width} #{pane_height}'
    )
    # One terminal cell shows two image pixels vertically. The default stream is 16:9.
    camera_width=$(( (camera_height - 1) * 32 / 9 ))
    max_width=$(( window_width / 2 ))
    (( camera_width > max_width )) && camera_width="$max_width"
    (( camera_width < 1 )) && camera_width=1
    tmux -L "$tmux_socket" resize-pane -t "$camera_pane" -x "$camera_width" || true
    exit 0
fi

dry_run=0
ip=""
for arg in "$@"; do
    if [[ "$arg" == --dry-run && "$dry_run" == 0 ]]; then
        dry_run=1
    elif [[ -z "$ip" && "$arg" != --* ]]; then
        ip="$arg"
    else
        usage
    fi
done
[[ -n "$ip" ]] || usage
if [[ ! "$ip" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ ]]; then
    usage
fi
IFS=. read -r a b c d <<< "$ip"
for part in "$a" "$b" "$c" "$d"; do
    (( 10#$part <= 255 )) || usage
done

export ROBOT_IP="$ip"
export ROBOT_DRY_RUN="$dry_run"
export ROBOT_USER="${ROBOT_USER:-pi}"
# For the robot's pi account, /home/pi is ~.
export ROBOT_REMOTE_BASE="/home/${ROBOT_USER}/robotrio"
export ROBOT_HOST_SOURCE="${ROBOT_HOST_SOURCE:-}"

script="$(readlink -f -- "${BASH_SOURCE[0]}")"
export ROBOT_LOCAL_BASE="$(dirname -- "$(dirname -- "$script")")"

if [[ ! -t 0 || ! -t 1 ]]; then
    if ! command -v ptyxis >/dev/null 2>&1; then
        printf 'Run this file from a terminal, or install Ptyxis.\n' >&2
        exit 1
    fi
    if [[ "$dry_run" == 1 ]]; then
        exec ptyxis --new-window -- bash "$script" --dry-run "$ip"
    fi
    exec ptyxis --new-window -- bash "$script" "$ip"
fi

if ! command -v tmux >/dev/null 2>&1; then
    printf 'tmux is required. Install it with: sudo apt install tmux\n' >&2
    exit 1
fi

tmux_config="$(mktemp)"
trap 'rm -f -- "$tmux_config"' EXIT
cat > "$tmux_config" <<'EOF'
set-option -g mouse on
set-option -g history-limit 10000
set-option -g pane-border-status top
set-option -g pane-border-format ' #{pane_title} '
bind-key -n C-Tab select-pane -t '{next}'
bind-key -n C-BTab select-pane -t '{previous}'
EOF

if [[ "${ROBOT_CAMERA_RENDERER:-}" == kitty ]]; then
    printf 'set-option -g allow-passthrough on\n' >> "$tmux_config"
fi

printf -v main_command '%q ' bash "$script" --ssh main
printf -v docker_command '%q ' bash "$script" --ssh docker
printf -v local_command '%q ' bash "$script" --local
printf -v camera_command '%q ' bash "$script" --camera

tmux_socket="robotrio-$$"
tmux -L "$tmux_socket" -f "$tmux_config" new-session -d -s robotrio -n robot "$main_command"
tmux -L "$tmux_socket" set-option -p -t robotrio:robot.0 allow-set-title off
tmux -L "$tmux_socket" select-pane -t robotrio:robot.0 -T main
docker_pane="$(tmux -L "$tmux_socket" split-window -h -p 50 -P -F '#{pane_id}' -t robotrio:robot.0 "$docker_command")"
tmux -L "$tmux_socket" set-option -p -t "$docker_pane" allow-set-title off
tmux -L "$tmux_socket" select-pane -t "$docker_pane" -T docker
sync_pane="$(tmux -L "$tmux_socket" split-window -v -p 20 -P -F '#{pane_id}' -t "$docker_pane" "$local_command")"
tmux -L "$tmux_socket" set-option -p -t "$sync_pane" allow-set-title off
tmux -L "$tmux_socket" select-pane -t "$sync_pane" -T sync
camera_pane="$(tmux -L "$tmux_socket" split-window -v -p 44 -P -F '#{pane_id}' -t "$docker_pane" "$camera_command")"
tmux -L "$tmux_socket" set-option -p -t "$camera_pane" allow-set-title off
tmux -L "$tmux_socket" select-pane -t "$camera_pane" -T camera
layout_command="$(printf '%q ' bash "$script" --layout "$tmux_socket" "$camera_pane" "$sync_pane")"
tmux -L "$tmux_socket" set-hook -w -t robotrio:robot window-resized "run-shell '$layout_command'"
bash "$script" --layout "$tmux_socket" "$camera_pane" "$sync_pane"
tmux -L "$tmux_socket" select-pane -t robotrio:robot.0
tmux -L "$tmux_socket" attach-session -t robotrio
