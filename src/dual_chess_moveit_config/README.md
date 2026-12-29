# MoveIt configuration

The package installs SRDF planning groups, kinematics, controller mappings,
joint limits, OMPL and Pilz configuration, and RViz settings. The desktop
planar launch consumes these resources with ros2_control mock interfaces.
`demo.launch.py` and `simulation_pipeline.launch.py` are alternate entry
points. Review their arguments with `ros2 launch … --show-args`.

See the [digital twin](../planar_scara_test/docs/simulation.md) for startup and
[ROS architecture](../docs/architecture/ros.md) for controller and action
routing. Before diagnosing plan failures, verify the selected profile, joint
state, planning group and collision scene.
