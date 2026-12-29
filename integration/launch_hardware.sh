#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/../scripts/workspace.sh"
source_workspace
exec python3 "$ROOT/bridge_supervisor.py" "$@"
