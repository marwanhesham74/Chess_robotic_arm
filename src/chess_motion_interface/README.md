# Workcell motion interface

The desktop imports the geometry and kinematic model. The separate
`motion_interface` node uses MoveIt services, TF, scene objects and action
execution to process ROS chess intent through the simulation pipeline.
`backend.py` handles planning services and actions, `scene.py` owns collision
objects and `mocks.py` supplies test publishers. The node requires a
consistent workcell profile and a current joint state.

See [ROS interfaces](../docs/architecture/ros.md) and
[simulation](../planar_scara_test/docs/simulation.md). The simulation integration exposes
vision inputs, pending a separately validated camera publisher.
