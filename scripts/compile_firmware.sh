#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/workspace.sh"
require_command arduino-cli
arduino-cli compile --fqbn arduino:avr:mega "$ROOT/firmware/mega_router" "$@"
for robot in uno_robot1 uno_robot2; do
    arduino-cli compile --fqbn arduino:avr:uno "$ROOT/firmware/$robot" "$@"
done
