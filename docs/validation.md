# Validation report

| Check | Observed result |
|---|---|
| ROS 2 Humble build | All seven packages completed with the existing symlink overlay and system setuptools. |
| Automated suite | 117 passed, 10 failed, plus 17 passing subtests. The same ten tests failed at baseline, when 110 passed. |
| Firmware | AVR core 1.8.8 compiled the three active sketches. All three HEX files matched the corresponding pre-edit build byte for byte. |
| Desktop | Offscreen idle startup and flipped-board selection passed. The standalone Qt entry point started and handled SIGTERM. |
| Mock simulation | Headless isolated DDS startup activated both arm controllers and the joint-state broadcaster. Shutdown deactivated the controllers. |
| Vision | CPU loaded the identical checkpoint and yielded 31 detections on an existing board JPEG. Preprocessing and stabilization regressions passed. |
| Hardware | Physical motion, homing, gripper performance, link-loss timing and electrical installation were not exercised. No firmware was flashed. |
| Camera and GPU | Kinect acquisition, interactive board calibration and CUDA inference were not exercised. |

The failing baseline checks concern Gazebo assembly and tuning, workcell
mounting, board TF expectations, legacy launch and bridge assumptions, source
URDF expectations, and a seven versus nine step conversion assertion. The
protected configurations and converter were retained. Reproduce with
`QT_QPA_PLATFORM=offscreen ./scripts/run_tests.sh -q src tests gui/tests computer_vision/tests`.
The active simulation check validated startup and controller readiness. Full
game execution and interactive RViz rendering were outside this run.

The inverse-kinematics refactor moved the existing solver into its own module
and kept the console imports. The trajectory formulas, calibration values,
limits and protocol were retained. The still-image vision tool uses an
explicit 576-pixel resolution for compatibility with the installed RF-DETR.
