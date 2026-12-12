# Destination comparison

Destination branch at inspection: 215470332f006b45f6c1cccf2c7c21214c8cd879. Replacement moves the workspace to root src; source baseline 7aa8ab2 is a different repository history. These comparisons must not be confused.

```text
 src/chess_brain_handover/.gitignore                |    4 +
 src/chess_brain_handover/LICENSE                   |   21 +
 src/chess_brain_handover/THIRD_PARTY_NOTICES.md    |    7 +
 .../chess_brain_handover/__init__.py               |   22 +
 .../chess_brain_handover/core.py                   |  549 +++++++++++
 .../chess_brain_handover/ros_node.py               |  197 ++++
 .../chess_brain_handover/selfplay.py               |   88 ++
 .../launch/chess_brain.launch.py                   |   27 +
 src/chess_brain_handover/package.xml               |   14 +
 .../reference/board_coordinates_64.csv             |   65 ++
 .../reference/vision_64cells_TEMPLATE.json         |  396 ++++++++
 .../resource/chess_brain_handover                  |    0
 src/chess_brain_handover/setup.cfg                 |    4 +
 src/chess_brain_handover/setup.py                  |  123 +++
 src/chess_brain_handover/tests/test_chess_brain.py |  243 +++++
 .../tests/test_complete_games.py                   |   69 ++
 .../tests/test_safe_rejection.py                   |   49 +
 .../chess_motion_interface/__init__.py             |    0
 .../chess_motion_interface/backend.py              |  256 +++++
 .../chess_motion_interface/geometry.py             |  128 +++
 .../chess_motion_interface/mocks.py                |  249 +++++
 .../chess_motion_interface/model.py                |   60 ++
 .../chess_motion_interface/node.py                 |  649 +++++++++++++
 .../chess_motion_interface/scene.py                |  195 ++++
 src/chess_motion_interface/package.xml             |    2 +
 .../resource/chess_motion_interface                |    0
 src/chess_motion_interface/setup.cfg               |    4 +
 src/chess_motion_interface/setup.py                |   14 +
 .../tests/test_descent_preflight.py                |  175 ++++
 .../tests/test_gazebo_workcell.py                  |   54 ++
 .../tests/test_geometry_operations.py              |  215 +++++
 .../tests/test_workcell_mounting.py                |   95 ++
 src/chess_workcell_description/README.md           |   47 +
 .../chess_workcell_description/__init__.py         |    0
 .../chess_workcell_description/assembly.py         |   45 +
 .../chess_workcell_description/mounting.py         |   58 ++
 .../config/workcell_bench_preview.yaml             |  155 +++
 .../config/workcell_sim.yaml                       |  152 +++
 .../launch/display.launch.py                       |   15 +
 .../meshes/chess_board.STL                         |  Bin 0 -> 684 bytes
 .../meshes/controle_box.STL                        |  Bin 0 -> 21784 bytes
 .../meshes/controle_box_refined.STL                |  Bin 0 -> 162584 bytes
 src/chess_workcell_description/package.xml         |    1 +
 .../reference/original/CMakeLists.txt              |   14 +
 .../config/joint_names_AssemBase.SLDASM.yaml       |    1 +
 .../reference/original/export.log                  |  232 +++++
 .../reference/original/launch/display.launch       |   20 +
 .../reference/original/launch/gazebo.launch        |   20 +
 .../reference/original/meshes/chess_board.STL      |  Bin 0 -> 684 bytes
 .../reference/original/meshes/controle_box.STL     |  Bin 0 -> 21784 bytes
 .../reference/original/package.xml                 |   21 +
 .../reference/original/urdf/AssemBase.SLDASM.csv   |    3 +
 .../reference/original/urdf/AssemBase.SLDASM.urdf  |  100 ++
 .../reference/provenance.json                      |    6 +
 .../resource/chess_workcell_description            |    0
 src/chess_workcell_description/setup.cfg           |    4 +
 src/chess_workcell_description/setup.py            |   12 +
 .../tests/test_assembly.py                         |   51 +
 .../urdf/workcell.macro.xacro                      |    9 +
 src/chess_workcell_description/urdf/workcell.urdf  |   49 +
 src/dual_chess_description/CMakeLists.txt          |   16 +
 .../config/chess_geometry.yaml                     |  109 +++
 .../config/chess_geometry_adaptive_sim.yaml        |  114 +++
 .../chess_geometry_upper_grasp_sim.yaml            |  109 +++
 .../launch/display.launch.py                       |   34 +
 src/dual_chess_description/launch/manual.launch.py |   17 +
 .../meshes/chess_board/Board_1_original.STL        |  Bin 0 -> 230684 bytes
 .../meshes/robot_arm/link0.STL                     |  Bin 0 -> 41384 bytes
 .../meshes/robot_arm/link1.STL                     |  Bin 0 -> 531584 bytes
 .../meshes/robot_arm/link2.STL                     |  Bin 0 -> 531584 bytes
 .../meshes/robot_arm/temporary_gripper_fixed.stl   |  Bin 0 -> 48084 bytes
 .../meshes/robot_arm/temporary_gripper_moving.stl  |  Bin 0 -> 24084 bytes
 .../meshes/robot_arm/temporary_wrist.stl           |  Bin 0 -> 16884 bytes
 .../meshes/scara_v2/base_link.STL                  |  Bin 0 -> 46584 bytes
 .../meshes/scara_v2/base_link_bench_500.STL        |  Bin 0 -> 46584 bytes
 .../meshes/scara_v2/link1.STL                      |  Bin 0 -> 358684 bytes
 .../meshes/scara_v2/link2.STL                      |  Bin 0 -> 250984 bytes
 .../meshes/scara_v2/link3.STL                      |  Bin 0 -> 223884 bytes
 .../meshes/scara_v2/link4.STL                      |  Bin 0 -> 127884 bytes
 .../meshes/scara_v2/link5.STL                      |  Bin 0 -> 21784 bytes
 src/dual_chess_description/package.xml             |   24 +
 .../reference/scara_v2/PROVENANCE.json             |    7 +
 .../reference/scara_v2/README.md                   |   14 +
 .../reference/scara_v2/meshes/base_link.STL        |  Bin 0 -> 46584 bytes
 .../reference/scara_v2/meshes/link1.STL            |  Bin 0 -> 358684 bytes
 .../reference/scara_v2/meshes/link2.STL            |  Bin 0 -> 250984 bytes
 .../reference/scara_v2/meshes/link3.STL            |  Bin 0 -> 223884 bytes
 .../reference/scara_v2/meshes/link4.STL            |  Bin 0 -> 127884 bytes
 .../reference/scara_v2/meshes/link5.STL            |  Bin 0 -> 21784 bytes
 .../reference/scara_v2/urdf/scara_v2.urdf          |  176 ++++
 .../reference/scara_v2/urdf/scara_v2.urdf.xacro    |  177 ++++
 src/dual_chess_description/rviz/dual_chess.rviz    |  128 +++
 .../scripts/check_urdf_structure.py                |   91 ++
 src/dual_chess_description/tests/test_board_cad.py |   73 ++
 .../tests/test_cad_integration.py                  |  126 +++
 .../tests/test_gripper_controller_fix.py           |   59 ++
 .../tests/test_scara_source.py                     |   40 +
 .../tests/test_temporary_wrist_gripper.py          |   69 ++
 .../tests/test_wrist_alignment.py                  |   86 ++
 .../urdf/arm/arm_cad.gazebo.xacro                  |   75 ++
 .../urdf/arm/arm_cad.macro.xacro                   |  196 ++++
 .../urdf/arm/scara_v2.macro.xacro                  |  210 ++++
 .../urdf/board/board.macro.xacro                   | 1008 ++++++++++++++++++++
 .../urdf/board/board_params_cad.xacro              |   19 +
 .../urdf/common/materials.xacro                    |   12 +
 .../urdf/dual_chess.urdf.xacro                     |   23 +
 src/dual_chess_moveit_config/CMakeLists.txt        |    6 +
 .../config/dual_chess.srdf                         |   40 +
 .../config/joint_limits.yaml                       |   45 +
 .../config/kinematics.yaml                         |   10 +
 src/dual_chess_moveit_config/config/moveit.rviz    |   90 ++
 .../config/moveit_controllers.yaml                 |   21 +
 .../config/ompl_planning.yaml                      |   33 +
 .../config/ros2_controllers.yaml                   |   33 +
 src/dual_chess_moveit_config/launch/demo.launch.py |   59 ++
 .../launch/simulation_pipeline.launch.py           |   27 +
 src/dual_chess_moveit_config/package.xml           |   36 +
 .../scripts/check_square_reach.py                  |  154 +++
 .../scripts/plan_square.py                         |  131 +++
 src/planar_scara_test/launch/planar.launch.py      |   32 +
 src/planar_scara_test/package.xml                  |   14 +
 .../planar_scara_test/__init__.py                  |    1 +
 src/planar_scara_test/planar_scara_test/cli.py     |  333 +++++++
 src/planar_scara_test/planar_scara_test/demo.py    |    8 +
 .../planar_scara_test/interactive_gui.py           |  140 +++
 src/planar_scara_test/resource/planar_scara_test   |    1 +
 src/planar_scara_test/setup.cfg                    |    4 +
 src/planar_scara_test/setup.py                     |    5 +
 src/scara_hardware_bridge/config/hardware.yaml     |   15 +
 src/scara_hardware_bridge/firmware/README.md       |    3 +
 .../scara_angle_controller.ino                     |  495 ++++++++++
 src/scara_hardware_bridge/package.xml              |    2 +
 .../resource/scara_hardware_bridge                 |    1 +
 .../scara_hardware_bridge/__init__.py              |    1 +
 .../scara_hardware_bridge/arduino_bridge_node.py   |  680 +++++++++++++
 .../scara_hardware_bridge/dry_run.py               |   11 +
 .../scara_hardware_bridge/joint_conversion.py      |   24 +
 .../scara_hardware_bridge/trajectory_bridge.py     |   16 +
 src/scara_hardware_bridge/setup.cfg                |    4 +
 src/scara_hardware_bridge/setup.py                 |    3 +
 src/scara_hardware_bridge/test/test_conversion.py  |    5 +
 141 files changed, 10484 insertions(+)
```
