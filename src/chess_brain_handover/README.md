# Chess intelligence

`core.py` supplies rules, move expansion and optional Stockfish players.
The desktop uses it as a Python library. The separate
`chess_brain.launch.py` starts the JSON-over-ROS coordinator with command,
vision, engine and robot acknowledgment inputs. `chess_selfplay` provides
a standalone engine test. The build provisions chess 1.11.2 and requires
Stockfish for engine modes. Its license and third-party notices are included.

Refer to the [ROS graph](../../docs/architecture/ros.md) before wiring a new
observation publisher. Software rules and execution acknowledgments do not
measure the physical board.
