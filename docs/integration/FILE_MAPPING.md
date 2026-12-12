# File integration map

Baseline: 7aa8ab2. Original paths are under Chess_Robot_M6_Merged_v5/simulation/ROS2/dual_chess_ws/src. Merge configuration/model changes; add planar packages separately. Preserve full chess, vision, gripper and vertical execution. Jazzy untested.

|Current|Original|Status|Action/dependencies and compatibility|
|---|---|---|---|
|src/chess_brain_handover/chess_brain_handover/_vendor/chess/__init__.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/chess_brain_handover/chess_brain_handover/_vendor/chess/engine.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/chess_brain_handover/chess_brain_handover/_vendor/chess/gaviota.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/chess_brain_handover/chess_brain_handover/_vendor/chess/pgn.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/chess_brain_handover/chess_brain_handover/_vendor/chess/polyglot.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/chess_brain_handover/chess_brain_handover/_vendor/chess/py.typed|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/chess_brain_handover/chess_brain_handover/_vendor/chess/svg.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/chess_brain_handover/chess_brain_handover/_vendor/chess/syzygy.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/chess_brain_handover/chess_brain_handover/_vendor/chess/variant.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/chess_workcell_description/config/workcell_bench_preview.yaml|chess_workcell_description/config/workcell_bench_preview.yaml|modified|Merge; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/dual_chess_description/urdf/arm/scara_v2.macro.xacro|dual_chess_description/urdf/arm/scara_v2.macro.xacro|modified|Merge; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/dual_chess_moveit_config/config/dual_chess.srdf|dual_chess_moveit_config/config/dual_chess.srdf|modified|Merge; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/dual_chess_moveit_config/config/joint_limits.yaml|dual_chess_moveit_config/config/joint_limits.yaml|modified|Merge; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/dual_chess_moveit_config/config/moveit.rviz|dual_chess_moveit_config/config/moveit.rviz|modified|Merge; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/dual_chess_moveit_config/config/ros2_controllers.yaml|dual_chess_moveit_config/config/ros2_controllers.yaml|modified|Merge; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/planar_scara_test/launch/planar.launch.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/planar_scara_test/package.xml|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/planar_scara_test/planar_scara_test/__init__.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/planar_scara_test/planar_scara_test/cli.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/planar_scara_test/planar_scara_test/demo.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/planar_scara_test/planar_scara_test/interactive_gui.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/planar_scara_test/resource/planar_scara_test|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/planar_scara_test/setup.cfg|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/planar_scara_test/setup.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/scara_hardware_bridge/config/hardware.yaml|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/scara_hardware_bridge/firmware/README.md|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/scara_hardware_bridge/firmware/scara_angle_controller/scara_angle_controller.ino|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/scara_hardware_bridge/firmware/scara_sync_controller/scara_sync_controller.ino|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/scara_hardware_bridge/package.xml|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/scara_hardware_bridge/resource/scara_hardware_bridge|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/scara_hardware_bridge/scara_hardware_bridge/__init__.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/scara_hardware_bridge/scara_hardware_bridge/arduino_bridge_node.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/scara_hardware_bridge/scara_hardware_bridge/dry_run.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/scara_hardware_bridge/scara_hardware_bridge/hardware_cli.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/scara_hardware_bridge/scara_hardware_bridge/hardware_daemon.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/scara_hardware_bridge/scara_hardware_bridge/joint_conversion.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/scara_hardware_bridge/scara_hardware_bridge/serial_interface.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/scara_hardware_bridge/scara_hardware_bridge/trajectory_bridge.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/scara_hardware_bridge/setup.cfg|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/scara_hardware_bridge/setup.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
|src/scara_hardware_bridge/test/test_conversion.py|—|new|Copy; review package.xml dependencies; adapt launch/controller APIs for Jazzy|
