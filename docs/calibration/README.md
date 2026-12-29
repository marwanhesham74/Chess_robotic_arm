# Calibration and runtime configuration

| Source | Parameters |
|---|---|
| `chess_workcell_description/config/workcell_bench_preview.yaml` | Bench placement and board geometry used by the desktop path |
| `chess_workcell_description/config/workcell_sim.yaml` | Alternate simulation workcell profile |
| `dual_chess_description/urdf/` | Geometry, frames, joint conventions and model limits |
| `dual_chess_moveit_config/config/` | Planner, controller and MoveIt limits |
| `planar_scara_test/inverse_kinematics.py` | Robot-specific Cartesian offsets, reference-square compensation and rotary bounds |
| `planar_scara_test/vertical_ik.py` | Vertical model and descent geometry |
| `scara_hardware_bridge/arduino_bridge_node.py` | Step conversion, rate gates and robot-specific gripper angles |
| `firmware/uno_robot*/` | Pinout, pulse timings, counters and servo pulse calibration |
| `computer_vision/` | Thresholds, enhancement, resolution and checkpoint selection |

J1 is expressed in metres, joint trajectories use radians for J2/J3 and
ROS durations use seconds plus nanoseconds. Serial segment durations are
milliseconds. X maps to J2, Y maps to J3 and Z maps to J1. The bridge and
firmware gate valid rates and ranges independently. The older bridge YAML
supports alternate tooling. Verify the entry point before using it as a
source of calibration.

Keep calibration with the exact hardware and profile it was commissioned
against. After position loss, verify physical HOME before re-zeroing.
