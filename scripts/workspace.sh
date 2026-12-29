#!/usr/bin/env bash
# Sourced by workspace entry points.
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
ROS_SETUP="${SCARA_ROS_SETUP:-/opt/ros/humble/setup.bash}"
WORKSPACE_SETUP="$ROOT/install_dual/local_setup.bash"

require_command() {
    command -v "$1" >/dev/null || { printf 'Required command missing: %s\n' "$1" >&2; return 1; }
}

source_ros() {
    [[ -r "$ROS_SETUP" ]] || { printf 'ROS setup missing: %s\n' "$ROS_SETUP" >&2; return 1; }
    source "$ROS_SETUP"
}

source_workspace() {
    source_ros || return
    [[ -r "$WORKSPACE_SETUP" ]] || { printf 'Run %s/scripts/build.sh first\n' "$ROOT" >&2; return 1; }
    source "$WORKSPACE_SETUP"
}

lock_session() {
    require_command flock || return
    local runtime="${XDG_RUNTIME_DIR:-${XDG_CACHE_HOME:-$HOME/.cache}}/dual-scara-chess"
    mkdir -p -- "$runtime" || return
    exec 9>"$runtime/$1.lock"
    flock -n 9 || { printf 'A %s session is already running\n' "$1" >&2; return 1; }
}
