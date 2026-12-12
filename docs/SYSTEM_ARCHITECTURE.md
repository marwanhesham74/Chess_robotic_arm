# System architecture

Square selection → seeded least-squares numerical IK → candidate joint goals → MoveIt OMPL RRTConnect collision planning → trajectory validation → Arduino buffer preparation → synchronized simulation/hardware start → completion feedback.

Description packages own CAD and measured geometry. MoveIt config owns planning groups, software limits and controllers. chess_motion_interface provides geometry and model helpers. planar_scara_test owns planar UI/IK/coordination. scara_hardware_bridge owns one persistent serial session and buffered execution.

Execution states: IDLE → PREPARING → READY → RUNNING → DONE. Rejection, failure, cancellation and timeout must release GUI execution locks only after both execution paths have stopped. Start synchronization is approximate, not hard real time.

Verified interface declarations: /robot1/trajectory and /robot1/prepare_trajectory use trajectory_msgs/JointTrajectory; /robot1/manual_angle uses std_msgs/Float64MultiArray; /robot1/start_trajectory and /robot1/execution_status use std_msgs/String; /arduino/set_home, enable, disable and stop use std_srvs/Trigger. Cancellation wiring requires further audit.
