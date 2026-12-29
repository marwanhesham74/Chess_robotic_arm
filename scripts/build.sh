#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/workspace.sh"
source_ros
require_command colcon
cd -- "$ROOT"
# Use Humble's system setuptools, which supports colcon's develop command.
export PYTHONNOUSERSITE="${PYTHONNOUSERSITE:-1}"
exec colcon build --base-paths src --build-base build_dual --install-base install_dual \
    --symlink-install --executor sequential "$@"
