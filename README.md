# Dual SCARA Chess Control

ROS 2 Humble source workspace for measured bench visualization, planar numerical IK, MoveIt planning, Robot1 Arduino execution and simulated Robot2 control. See [validation](docs/VALIDATION.md) for tested scope and remaining limitations. Exact baseline changes: [file mapping](docs/integration/FILE_MAPPING.md), [new files](docs/integration/NEW_FILES.md), [modified files](docs/integration/MODIFIED_FILES.md), and [component patches](docs/integration/patches).

Active [Arduino firmware](src/scara_hardware_bridge/firmware/scara_angle_controller/scara_angle_controller.ino). The chess_brain_handover package is included because retained chess-motion modules import it.

```mermaid
flowchart LR
 GUI --> IK --> MoveIt --> Bridge --> Arduino --> Motors
 MoveIt --> Simulation
```

Build on Ubuntu 22.04 with ROS 2 Humble, MoveIt 2, ros2_control, xacro, NumPy, SciPy and PySerial installed:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch planar_scara_test planar.launch.py
```

Robot1 home is model (J1=0 m,J2=90°,J3=0°). Hardware home is (0°,0°). Model limits are software limits, not mechanically certified travel. Hardware remains open loop; DONE reports pulse execution, not measured position.

Read [Jazzy integration](docs/JAZZY_INTEGRATION.md), [hardware setup](docs/HARDWARE_SETUP.md), and [architecture](docs/SYSTEM_ARCHITECTURE.md) before hardware use. Never run multiple serial owners. Physical emergency stop must be independent.
