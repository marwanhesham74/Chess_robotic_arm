# ROS 2 architecture

| Package ID | Role and entry points |
|---|---|
| [planar_scara_test](../../src/planar_scara_test/README.md) | Active desktop motion path. `planar.launch.py`, `planar_cli`, `planar_gui` and `chess_game_gui`. |
| [scara_hardware_bridge](../../src/scara_hardware_bridge/README.md) | `arduino_bridge_node` and shared Mega USB transport. Started separately from simulation. |
| [dual_chess_description](../../src/dual_chess_description/README.md) | Robot and board model, mesh resources, display launches. |
| [dual_chess_moveit_config](../../src/dual_chess_moveit_config/README.md) | MoveIt groups, limits, planners, controller mappings and alternate launches. |
| [chess_workcell_description](../../src/chess_workcell_description/README.md) | Enclosure and workcell assembly profiles. |
| [chess_motion_interface](../../src/chess_motion_interface/README.md) | Geometry and kinematic model used by desktop runtime. Separate ROS chess motion node used by the integration pipeline. |
| [chess_brain_handover](../../src/chess_brain_handover/README.md) | Chess rules and engine library. Separate `chess_brain_node` used by the integration pipeline. |

```mermaid
flowchart LR
    Worker[Desktop motion worker] -->|plan_kinematic_path| MoveGroup[move_group]
    Worker -->|execute_trajectory action| MoveGroup
    MoveGroup -->|FollowJointTrajectory| Control[Mock controller manager]
    Control -->|joint_states| State[robot_state_publisher]
    State -->|tf and tf_static| RViz
    Control -->|joint_states| Worker
    Worker -->|arm prepare and start topics| Bridge[Arduino bridge]
    Bridge -->|arm execution_status| Worker
    Worker <-->|arm arduino Trigger services| Bridge
```

MoveIt also exposes `/check_state_validity` for collision preflights. The
controller manager starts `joint_state_broadcaster`, `robot1_controller`
and `robot2_controller`. Joint states on this path originate at mock
controllers, including during coordinated hardware replay.

The separate `simulation_pipeline.launch.py` connects
`chess_brain_node` to `motion_interface` through JSON in
`/chess/move_plan`, `/chess/state` and `/chess/robot_ack`, with
`/chess/safety_ready` as a Bool. It exposes vision-related subscriptions
including `/chess/vision/board`, `/chess/vision/board_pose` and
`/chess/vision/pieces`. The integrated RF-DETR executable currently has
no publisher for these interfaces.

The ROS package names and executable aliases remain compatibility identifiers.
The runtime profile comes from the launch and installed share directories.
Read the package interface definitions before adding ROS publishers.
