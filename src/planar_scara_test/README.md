# Desktop motion coordination

The package provides the planar MoveIt launch, chess desktop, diagnostic
console and interactive markers. The ROS package ID remains compatible with
previous launches. The desktop entry point and operator workflows are covered
in the [desktop guide](../../gui/README.md).

`inverse_kinematics.py` loads installed workcell geometry and solves bounded
J2/J3 candidates. `cli.py` selects and executes plans. `combined_motion.py`
coordinates mock and physical trajectories. `vertical_ik.py` and
`vertical_motion.py` handle constrained descent. `motion_worker.py`
dispatches motion from Qt without blocking the GUI event loop.

Use the [simulation launcher](../../simulation/README.md) for mock controllers.
The planner requires valid joint state, consistent geometry and MoveIt
services. In hardware mode verify bridge status and physical HOME before
execution. See [algorithms](../../docs/algorithms/motion.md).
