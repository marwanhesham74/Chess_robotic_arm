# Motion planning and inverse kinematics

The active desktop path loads the workcell profile and URDF from the ROS share
directories. The world-frame square center comes from board geometry.
The model composes rigid joint transforms along each arm's URDF chain.
J1 is prismatic in metres. J2 and J3 are rotary in radians internally.
CLI joint values entered by operators are degrees.

```mermaid
flowchart LR
    A[World XY square center] --> B[Calibrated board reference and bounded IK]
    B --> C[J2/J3 candidates]
    C --> D[MoveIt planning from joint snapshot]
    D --> E[Trajectory construction and collision preflight]
    E --> F[Mock execution or synchronized hardware replay]
```

Let \(p_{xy}(q)\) be the XY coordinates of the front shaft from forward
kinematics at reference J1, with \(q=(q_2,q_3)\). The active solver minimizes
\(\|p_{xy}(q)-t\|_2^2\) under rotary limits from multiple initial seeds.
For a calibrated candidate \(q_0\), the final target is
\(t=p_{xy}(q_0)+\Delta_{arm}\), with Cartesian offsets and reference-square
transfers taken from `inverse_kinematics.py`. The final correction accepts a
residual below 10 µm in the model. This is a numerical acceptance criterion.
Physical accuracy requires independent measurement. The active planar solver
uses bounded numerical optimization against the URDF.

The default smooth planning order is Pilz PTP then OMPL RRTConnect. The
separate direct/final-angle case has its own preflight. Candidate selection,
state validity, timing, trajectory construction and controller execution are
distinct steps. `combined_motion.py` can compose planar and vertical waypoints
and splits segments around gripper events. `vertical_ik.py` uses model and
mesh geometry to derive clearance. `vertical_motion.py` executes constrained
Z moves and `z_recovery.py` handles its existing dry-run recovery path.

A pick-and-place operation travels at clearance, descends at the source,
closes the gripper, lifts, transfers, descends at the destination, opens,
then retracts. Capture and special moves may expand into multiple operations.
The bridge converts absolute joints to step targets and timed segments.
The UNO distributes pulses within each segment. Firmware counters represent
emitted steps. See [synchronization](../../integration/README.md).
