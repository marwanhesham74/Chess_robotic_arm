import copy
import math
import time
import uuid

import numpy as np
import rclpy

from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from moveit_msgs.msg import RobotTrajectory
from moveit_msgs.srv import GetStateValidity
from moveit_msgs.action import ExecuteTrajectory


def execute_vertical(
    node, action, snapshot, home, target,
    hardware, prepare_pub, start_pub,
    statuses, cancelled
):

    from .cli import wait, wait_status, check_cancel

    names = [
        "robot1_joint1",
        "robot1_joint2",
        "robot1_joint3"
    ]

    positions = dict(zip(
        snapshot.name,
        snapshot.position
    ))

    start = [
        float(positions[name])
        for name in names
    ]

    if not 0.04923 <= start[0] <= home + 0.0002:
        raise RuntimeError("Invalid current Z position")

    if not 0.04923 <= target <= home:
        raise RuntimeError("Invalid vertical target")

    validity = node.create_client(
        GetStateValidity,
        "/check_state_validity"
    )

    if not validity.wait_for_service(timeout_sec=5):
        raise RuntimeError("Collision checker unavailable")

    # Validate vertical path before execution.
    for z in np.linspace(
        start[0],
        target,
        max(2, math.ceil(abs(start[0]-target)/0.0005)+1)
    ):

        check_cancel(cancelled)

        req = GetStateValidity.Request()
        req.group_name = "robot1"

        req.robot_state.joint_state = copy.deepcopy(snapshot)

        p = list(snapshot.position)

        p[snapshot.name.index("robot1_joint1")] = float(z)

        req.robot_state.joint_state.position = p

        result = wait(
            node,
            validity.call_async(req),
            5
        )

        if not result.valid:
            raise RuntimeError(
                f"Vertical collision at J1={z:.6f}"
            )

    # First move down, then raise again.
    for a, b in [(start[0], target)]:

        check_cancel(cancelled)

        # Conservative initial vertical speed: 10 mm/s
        T = max(0.5, abs(b-a)/0.010)
        ms = math.ceil(T*1000)

        jt = JointTrajectory()
        jt.joint_names = names

        first = JointTrajectoryPoint()
        first.positions = [a, start[1], start[2]]

        last = JointTrajectoryPoint()
        last.positions = [b, start[1], start[2]]

        last.time_from_start.sec = ms // 1000
        last.time_from_start.nanosec = (
            ms % 1000
        ) * 1000000

        jt.points = [first, last]

        traj = RobotTrajectory()
        traj.joint_trajectory = jt

        token = uuid.uuid4().hex

        if hardware:

            prepared = copy.deepcopy(jt)
            prepared.header.frame_id = token

            prepare_pub.publish(prepared)

            wait_status(
                node, statuses, token,
                {"READY"}, cancelled, 15
            )

        goal = wait(
            node,
            action.send_goal_async(
                ExecuteTrajectory.Goal(trajectory=traj)
            )
        )

        if not goal.accepted:
            raise RuntimeError("Vertical execution rejected")

        try:

            if hardware:
                start_pub.publish(String(data=token))

            future = goal.get_result_async()

            deadline = time.monotonic() + T + 20

            while True:

                check_cancel(cancelled)

                status = statuses.get(token, {})
                state = status.get("state")

                if hardware and state in ("FAILED", "REJECTED"):
                    raise RuntimeError(str(status))

                sim_done = future.done()

                if sim_done:
                    if future.result().result.error_code.val != 1:
                        raise RuntimeError("Vertical simulation failed")

                hw_done = not hardware or state == "DONE"

                if sim_done and hw_done:
                    break

                if time.monotonic() >= deadline:
                    raise TimeoutError("Vertical timeout")

                rclpy.spin_once(node, timeout_sec=0.02)

        except BaseException:
            goal.cancel_goal_async()
            raise

        print(
            f"VERTICAL DONE: J1={b*1000:.3f} mm",
            flush=True
        )
