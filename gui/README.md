# Desktop control station

The PyQt5 application presents the confirmed chessboard, legal moves, game
controls, manual square and joint targets, execution status and logs. Select
a game mode and execution backend, then press **Start mode**. The desktop
launcher opens with Game Only selected and game execution stopped.

| Backend | Requirements |
| --- | --- |
| Game Only | Local chess rules and Stockfish for AI players |
| Simulation | ROS 2 and MoveIt with simulated controllers |
| Hardware | ROS 2, serial bridge and commissioned workcell |

Use **Manual Test** to select a square, and **Plan approach (no movement)** to
preview the approach. Selecting a square marks a target. Execution requires
a separate operator action. Gripper control remains interlocked with the Z
cycle. Model joint states are derived from the controller state and provide
no physical position measurement. Follow the
[hardware startup procedure](../src/docs/integration.md) before selecting
Hardware. **Software motion stop** sends a software stop request.

## Implementation

The [planar ROS package](../src/planar_scara_test) installs the GUI. The
existing desktop module entry point remains available. The planar_gui
executable opens the smaller RViz diagnostic console.

| Module | Responsibility |
| --- | --- |
| desktop_application.py | Qt and ROS startup, tablet adapter hookup and shutdown |
| chess_game_gui.py | Operator commands and game and motion coordination |
| control_station_layout.py | Settings, board, control, history and log panels |
| control_station_theme.py | Dark Qt stylesheet |
| chessboard_widget.py | FEN rendering, board orientation and square selection |
| chess_game_core.py | Game state and engine selection |
| motion_worker.py | Worker thread that calls the existing ROS motion stack |

Motion commands go through the worker into the ROS motion stack. The GUI
consumes joint states and trajectory action status. The shared tablet adapter
keeps the existing ownership rules.

## Running and troubleshooting

After building and sourcing the workspace, run ./gui/launch_gui.sh from the
repository root. Follow the [simulation guide](../src/planar_scara_test/docs/simulation.md) to
bring up planning and simulated controllers. Run the idle startup and board
selection check without a display using the same sourced workspace.

    QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s gui/tests -v

A blank joint display indicates that joint state messages have not arrived.
Check the ROS domain and launch status. If an AI player fails to start, check
that Stockfish is installed. Review the status and log tabs for current
hardware commissioning checks.
