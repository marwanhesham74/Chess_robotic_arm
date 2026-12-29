#!/usr/bin/env bash

export INNO_WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
ROOT="$INNO_WORKSPACE"
export ROS_LOG_DIR="$ROOT/tablet_logs/ros"
mkdir -p "$ROS_LOG_DIR"

unset AMENT_PREFIX_PATH
unset COLCON_PREFIX_PATH
unset CMAKE_PREFIX_PATH
unset PYTHONPATH
unset LD_LIBRARY_PATH
unset ROS_PACKAGE_PATH

source /opt/ros/humble/setup.bash
source "$ROOT/install_dual/local_setup.bash"

export ROS_DOMAIN_ID=42
export PYTHONUNBUFFERED=1

cd "$ROOT"
