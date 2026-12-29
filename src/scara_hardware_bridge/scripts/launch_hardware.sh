#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/../../scripts/workspace.sh"
source_workspace
export INNO_WORKSPACE="$ROOT"
exec python3 "$ROOT/src/scara_hardware_bridge/scara_hardware_bridge/bridge_supervisor.py" "$@"
