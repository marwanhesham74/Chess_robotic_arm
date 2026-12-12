# Jazzy integration reference

Baseline inspected: original Chess_Robot_New history includes 7aa8ab2 (bench joint conventions), 223a649 (Humble compatibility), and eead24e (measured bench preview). Jazzy build/runtime has not been tested. Merge the changes below into the full stack; do not replace its gameplay, vision, engine, gripper, vertical control or Robot2 hardware interfaces.

| Source | Integration operation | Dependencies / compatibility |
|---|---|---|
| dual_chess_description/urdf | Merge planar conventions and J3 alignment after reviewing exact transforms | xacro; preserve original full-axis model |
| chess_workcell_description/config/workcell_bench_preview.yaml | Select measured profile explicitly | Preserve measured mounting and board transforms |
| dual_chess_moveit_config/config | Merge limits, planar SRDF groups and controller joint lists | Review Jazzy MoveIt and ros2_control schemas |
| planar_scara_test | Add separate planar launch, numerical IK, GUI and execution coordination | rclpy, NumPy, SciPy, MoveIt messages |
| chess_motion_interface | Merge shared geometry/FK helpers only where needed | Preserve full gameplay orchestration |
| scara_hardware_bridge | Add ROS-native Robot1 bridge independently | PySerial, trajectory_msgs, std_msgs, std_srvs |
| scara_hardware_bridge/firmware/scara_angle_controller | Compile/upload separately after review | Arduino AVR UNO; Timer1 reserved |

Recommended order: review baseline diffs; merge model/config changes; build descriptions; validate FK and square mapping; add planar groups; test collision planning; add GUI; add bridge in dry-run; compile firmware; perform separately authorized physical commissioning.

Acceptance: retain full gameplay; validate both model homes; validate inactive-arm parking; reject J1 in planar commands; verify joint names/timing; test prepare/start IDs, cancellation and failures; verify no competing serial owners. Mathematical IK coverage is distinct from collision-free execution and physical reachability. Historical 64/64 coverage requires reproduction on the selected model before being treated as current evidence.

The exhaustive [file map](integration/FILE_MAPPING.md), [new files](integration/NEW_FILES.md), [modified files](integration/MODIFIED_FILES.md), [component patches](integration/patches) and [destination comparison](integration/DESTINATION_COMPARISON.md) identify changes against baseline 7aa8ab2. Each component patch includes newly introduced files, not only modified files. Package manifests define the required dependency closure, including chess_brain_handover. Retain full gameplay and hardware control groups alongside the new planar groups. Review runtime interfaces against SYSTEM_ARCHITECTURE.md before adding hardware execution. Jazzy compatibility remains untested.
