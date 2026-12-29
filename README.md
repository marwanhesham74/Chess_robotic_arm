# Dual SCARA Robotic Chess System

Two calibrated SCARA arms share a chess workcell. The desktop control station
coordinates chess rules, Stockfish, manual controls and robot status. MoveIt 2
plans collision-checked motion in a CAD-based digital twin. An Arduino Mega
routes buffered stepper and gripper commands to one Arduino UNO per arm.
A standalone RF-DETR application inspects chess pieces with a Kinect v1 or
recorded image.

The engineering objective is to preserve an explicit boundary between game
intent, validated trajectories, and physical execution while supporting
development on mock controllers.

```mermaid
flowchart LR
    Player --> Desktop[Desktop control station]
    Desktop <--> Engine[Chess rules and Stockfish]
    Desktop <--> Motion[ROS 2 motion worker and MoveIt 2]
    Motion <--> Twin[ros2_control mock controllers and RViz]
    Motion <--> Bridge[ROS 2 hardware bridge]
    Bridge <-->|USB serial| Mega[Arduino Mega router]
    Mega <-->|UART| UNO1[Arduino UNO Robot 1]
    Mega <-->|UART| UNO2[Arduino UNO Robot 2]
    UNO1 --> Arm1[Steppers and gripper]
    UNO2 --> Arm2[Steppers and gripper]
    Kinect --> Vision[Standalone RF-DETR detector]
    Vision --> Observation[Image overlay or optional still-image piece placement]
```

## Setup

Use Ubuntu 22.04, ROS 2 Humble, Python 3.10, ROS development tools and an
initialized rosdep database. Install remaining system dependencies with rosdep
and provide Qt 5, Stockfish, pyserial and pytest. The chess package provisions
its pinned chess rules dependency on first build or uses a matching local copy.

```bash
sudo apt install python3-colcon-common-extensions python3-rosdep python3-pip \
    python3-pyqt5 python3-serial python3-pytest stockfish
./src/scripts/install_dependencies.sh
./src/scripts/build.sh
./src/scripts/system_check.sh
```

## Operation

Run the simulation and desktop commands in separate terminals. These settings
join the mock controller graph on DDS domain 43 with local discovery.

```bash
./src/scripts/launch_simulation.sh
ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1 ./gui/launch_gui.sh
```

For a commissioned physical workcell, review [wiring](firmware/wiring/wiring.md)
and [startup, verification and shutdown](src/docs/integration.md) first. The
hardware workflow uses the domain-42 digital twin and the registered Mega.

```bash
source ./src/scripts/integration_env.sh
ros2 launch planar_scara_test chess_game.launch.py
# In a separate terminal, after physical preparation
./src/scara_hardware_bridge/scripts/launch_hardware.sh
```

The combined launch starts its own desktop window. Opening the desktop
requires an operator action before motion. Use Game Only for local chess,
Simulation for mock motion, and Hardware only after initialization and
physical HOME verification. The pulse counters report commanded position.
Physical E-stop and power isolation are separate from the software STOP.

```bash
./src/scripts/compile_firmware.sh
./src/scripts/run_tests.sh
python3 -m computer_vision.board_observation /path/to/board.jpg
python3 -m computer_vision.chess_piece_detector
```

## Repository guide

| Location | Responsibility |
|---|---|
| [src/](src/docs/architecture/ros.md) | Seven ROS packages, CAD, motion planning and ROS interfaces |
| [gui/](gui/README.md) | Desktop launcher and Qt subsystem guide |
| [computer_vision/](computer_vision/README.md) | Detector, model, Kinect adapter and vision tests |
| [firmware/](firmware/README.md) | Three active Arduino sketches |
| [simulation/](src/planar_scara_test/docs/simulation.md) | Digital twin startup and diagnostics |
| [integration/](src/docs/integration.md) | Hardware bring-up, supervision and protocol |
| [docs/](src/docs/README.md) | Engineering references, validation and release checklist |
| src/scripts/ | Setup, build, simulation and system checks |

See the [validation report](src/docs/validation.md) for exercised configurations
and baseline failures. Camera observations currently stay within the
standalone vision tools. Physical synchronization, recovery and motion remain
commissioning activities. Future work includes timestamped board observations
and reconciliation with legal game state before any execution request.

Review the [publication checklist](src/docs/publication.md) before releasing
source, CAD or model weights.
