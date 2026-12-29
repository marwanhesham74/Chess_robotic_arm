# Dual-arm robot description

`urdf/dual_chess.urdf.xacro` assembles the robot arms and chessboard with the
workcell geometry. Arm and board macros resolve meshes through this package.
`display.launch.py` and `manual.launch.py` provide visualization tools.
`reference/` records provenance and source CAD geometry. Build the overlay
before expanding Xacro so ROS can resolve its package resources.

The desktop uses mock hardware mode and the bench profile. Geometry and
calibration are described in the [configuration guide](../../docs/calibration/README.md).
