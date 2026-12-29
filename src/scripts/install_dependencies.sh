#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/workspace.sh"
source_ros
require_command rosdep
exec rosdep install --from-paths "$ROOT/src" --ignore-src --rosdistro humble "$@"
