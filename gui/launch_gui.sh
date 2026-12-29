#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/../src/scripts/workspace.sh"
source_workspace
lock_session desktop
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export INNO_WORKSPACE="$ROOT"
unset INNO_TABLET_EXECUTION
exec python3 -m planar_scara_test.chess_game_gui "$@"
