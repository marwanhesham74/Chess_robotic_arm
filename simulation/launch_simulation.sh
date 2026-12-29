#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/../scripts/workspace.sh"
source_workspace
lock_session simulation
# Default to a local DDS graph separate from the hardware supervisor's domain 42.
export ROS_DOMAIN_ID="${SCARA_SIMULATION_DOMAIN_ID:-43}"
if [[ "$ROS_DOMAIN_ID" == 42 ]]; then
    printf 'Choose a simulation domain other than the hardware domain (42).\n' >&2
    exit 1
fi
export ROS_LOCALHOST_ONLY=1
export SCARA_BRIDGE_MODE=DRY_RUN
exec ros2 launch planar_scara_test planar.launch.py gui:=false "$@"
