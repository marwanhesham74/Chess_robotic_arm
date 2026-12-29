# Digital twin

The default simulation launcher uses mock ros2_control hardware, an isolated
local DDS domain and RViz. It does not start a serial bridge. The CAD model
and collision settings are loaded from installed package resources.

```bash
./src/scripts/build.sh
./src/scripts/launch_simulation.sh
ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1 ./gui/launch_gui.sh
```

Use `rviz:=false` for headless planner startup. The simulator uses domain 43 by
default. If overriding `SCARA_SIMULATION_DOMAIN_ID`, use that same domain for
the desktop and inspection tools. Select Simulation in the desktop before
requesting robot operations. In a sourced shell inspect `ros2 control
list_controllers` and `ros2 topic echo /joint_states --once` on the same domain.

`dual_chess.urdf.xacro` assembles meshes, arm joints, board and mock interfaces.
Workcell YAML and Xacro place the board and enclosure in the world frame.
The MoveIt SRDF defines groups and collision exemptions. Joint limits,
controllers, KDL and planning pipeline parameters live in the MoveIt config
package. The joint state broadcaster feeds robot_state_publisher, which
publishes the robot transforms used by RViz.

The separate `dual_chess_moveit_config simulation_pipeline.launch.py`
exercises ROS-level chess and motion nodes. Inspect its launch arguments and
profile before use. It is a different entry point from the desktop twin.
