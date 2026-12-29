#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/workspace.sh"
source_workspace
cd -- "$ROOT"
# The unit suite does not require pytest's automatically discovered ROS plugins.
export PYTEST_DISABLE_PLUGIN_AUTOLOAD="${PYTEST_DISABLE_PLUGIN_AUTOLOAD:-1}"
if (( $# )); then
    exec python3 -m pytest -o "cache_dir=$ROOT/src/.workspace/pytest-cache" "$@"
fi
exec python3 -m pytest -o "cache_dir=$ROOT/src/.workspace/pytest-cache" -q src
