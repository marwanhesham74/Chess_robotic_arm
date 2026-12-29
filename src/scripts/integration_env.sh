#!/usr/bin/env bash

source "$(dirname -- "${BASH_SOURCE[0]}")/workspace.sh"
export INNO_WORKSPACE="$ROOT"
export ROS_LOG_DIR="$ROOT/src/.workspace/tablet_logs/ros"
mkdir -p "$ROS_LOG_DIR"

unset AMENT_PREFIX_PATH
unset COLCON_PREFIX_PATH
unset CMAKE_PREFIX_PATH
unset PYTHONPATH
unset LD_LIBRARY_PATH
unset ROS_PACKAGE_PATH

source_workspace || return

export ROS_DOMAIN_ID=42
export PYTHONUNBUFFERED=1

cd "$ROOT"
