#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/workspace.sh"
require_command arduino-cli

build_root="$ROOT/src/.workspace/firmware"
mkdir -p "$build_root"
export ARDUINO_BUILD_CACHE_PATH="${ARDUINO_BUILD_CACHE_PATH:-$build_root/cache}"
arduino-cli compile --fqbn arduino:avr:mega --build-path "$build_root/mega_router" \
    "$ROOT/firmware/mega_router" "$@"
for robot in uno_robot1 uno_robot2; do
    arduino-cli compile --fqbn arduino:avr:uno --build-path "$build_root/$robot" \
        "$ROOT/firmware/$robot" "$@"
done
