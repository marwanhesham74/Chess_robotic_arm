# Host and controller protocol

The host uses one exclusive USB serial connection at 115200 baud. Frames
are ASCII terminated by LF. The Mega routes each `R1 ` or `R2 ` prefixed
host line to its corresponding UNO and prefixes controller responses on return.
See the [controller documentation](../../firmware/README.md) for wire commands and
[pin mapping](../../firmware/wiring/wiring.md) for serial links.

| Host operation | Wire exchange |
|---|---|
| Register verified home | `SET_HOME` → `ACK` |
| Arm motion | `ENABLE` → `ACK` |
| Load targets | `BEGIN n`, then `SEG x y z ms` per record → `ACK` for each |
| Execute buffer | `RUN` → `DONE` after motion |
| Drive gripper | `GRIP angle` → `ACK` |
| Cancel | `STOP` or `DISABLE` → `ACK` |
| Error | `FAULT …`, reset markers or serial timeout |

X, Y and Z are absolute step targets. The duration is milliseconds. The
trajectory paths check segment count, numbers, start position, rates and
ranges. The bridge waits up to two seconds for ordinary ACK and planned
duration plus five seconds for DONE. A tokenized preloaded trajectory waits
up to 20 seconds for its ROS start event. STOP and DISABLE can consume a
late DONE or FAULT while waiting for ACK.

`/<arm>/prepare_trajectory` takes a ROS JointTrajectory with its
`header.frame_id` carrying the coordination token. `/<arm>/start_trajectory`
takes the same token as a String. `/<arm>/execution_status` reports JSON
with `id`, `state` and `detail`. The `/<arm>/arduino/*` Trigger services
expose HOME, enable, stop, disable, gripper and status controls. Legacy
trajectory and manual angle topic endpoints remain present. The manual angle
path is rejected in XYZ mode. Status position values represent step counters
or host estimates.
