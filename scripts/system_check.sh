#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/workspace.sh"
source_workspace
require_command ros2
for package in chess_brain_handover chess_motion_interface chess_workcell_description \
    dual_chess_description dual_chess_moveit_config planar_scara_test scara_hardware_bridge; do
    ros2 pkg prefix "$package"
done
python3 -c 'import numpy, scipy, serial, xacro, yaml; print("Core Python imports available")'
python3 -c 'from PyQt5 import QtWidgets; print("Desktop Qt bindings available")'
df -h "$ROOT"
