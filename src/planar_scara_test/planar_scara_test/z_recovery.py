"""Simulation-only vertical recovery before restart."""

import os
import copy
import math
import time

import numpy as np
import rclpy

from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from moveit_msgs.msg import RobotTrajectory
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.srv import GetStateValidity

from .ros_executor import executor_for
from .cli import wait, check_cancel
from . import combined_motion as motion


def recover_z(node):

    if os.environ.get("SCARA_BRIDGE_MODE") != "DRY_RUN":
        raise RuntimeError("Z recovery is Simulation only")

    states = []
    cancelled = [False]

    names = [
        f"robot{a}_joint{i}"
        for a in (1, 2)
        for i in (1, 2, 3)
    ]

    resources = []
    checker = None
    action = None

    previous_arm = motion.ARM

    def on_state(msg):
        states.append(msg)

    def on_cancel(msg):
        cancelled[0] = True

    def spin():
        rclpy.spin_once(
            node,
            timeout_sec=0.05,
            executor=executor_for(node)
        )

    def snapshot():

        count = len(states)
        deadline = time.monotonic() + 5

        while time.monotonic() < deadline:

            check_cancel(cancelled)
            spin()

            if len(states) > count:

                msg = copy.deepcopy(states[-1])
                lookup = dict(zip(msg.name, msg.position))

                if all(
                    n in lookup and math.isfinite(lookup[n])
                    for n in names
                ):
                    return msg, lookup

        raise RuntimeError("Fresh joint feedback unavailable")

    try:

        resources.append(
            node.create_subscription(
                JointState,
                "/joint_states",
                on_state,
                10
            )
        )

        resources.append(
            node.create_subscription(
                String,
                "/planar/cancel_execution",
                on_cancel,
                10
            )
        )

        checker = node.create_client(
            GetStateValidity,
            "/check_state_validity"
        )

        action = ActionClient(
            node,
            ExecuteTrajectory,
            "/execute_trajectory"
        )

        if not checker.wait_for_service(timeout_sec=5):
            raise RuntimeError("Collision checker unavailable")

        if not action.wait_for_server(timeout_sec=5):
            raise RuntimeError("MoveIt unavailable")

        initial, original = snapshot()

        for arm in ("robot1", "robot2"):

            check_cancel(cancelled)

            motion.configure_arm(arm)

            current, lookup = snapshot()

            start = np.array([
                lookup[n] for n in motion.NAMES
            ])

            if abs(start[0] - motion.Z_HOME) <= 0.0001:

                print(
                    f"Z RECOVERY: {arm} already HOME",
                    flush=True
                )

                continue

            target = start.copy()
            target[0] = motion.Z_HOME

            # Existing limits and trajectory timing.
            trajectory = motion.make_trajectory(
                [start, target],
                direct=True,
                z_cycle=True
            )

            # Validate the entire vertical path.
            count = max(
                1,
                math.ceil(abs(target[0] - start[0]) / 0.0005)
            )

            indices = [
                current.name.index(n)
                for n in motion.NAMES
            ]

            for u in np.linspace(0.0, 1.0, count + 1):

                check_cancel(cancelled)

                req = GetStateValidity.Request()

                # Check the complete robot state.
                req.group_name = arm

                req.robot_state.joint_state = (
                    copy.deepcopy(current)
                )

                positions = list(current.position)

                for i, value in zip(
                    indices,
                    start + (target - start) * u
                ):
                    positions[i] = float(value)

                req.robot_state.joint_state.position = positions

                response = wait(
                    node,
                    checker.call_async(req),
                    5
                )

                if response is None:
                    raise RuntimeError(
                        "Z recovery collision checker unavailable"
                    )

                if not response.valid:

                    contacts = [
                        (c.contact_body_1, c.contact_body_2)
                        for c in response.contacts
                    ]

                    print(
                        "Z RECOVERY COLLISION DEBUG:",
                        "ARM=", arm,
                        "PROGRESS=", float(u),
                        "Z=", float((start + (target-start)*u)[0]),
                        "CONTACTS=", contacts,
                        flush=True
                    )

                    # Compare against the original motion checker.
                    req.group_name = arm

                    scoped = wait(
                        node,
                        checker.call_async(req),
                        5
                    )

                    print(
                        "ORIGINAL ARM CHECK:",
                        scoped.valid if scoped is not None else None,
                        flush=True
                    )

                    raise RuntimeError(
                        f"Z recovery collision: {arm}; "
                        f"contacts={contacts}"
                    )

            motion.confirm_state(
                node,
                states,
                [lookup[n] for n in names],
                cancelled,
                names=names
            )

            check_cancel(cancelled)

            msg = RobotTrajectory()
            msg.joint_trajectory = trajectory

            print(
                f"Z RECOVERY START: {arm} "
                f"{start[0]*1000:.3f} -> "
                f"{target[0]*1000:.3f} mm",
                flush=True
            )

            motion.simulate(
                node,
                action,
                msg,
                cancelled
            )

            expected = dict(lookup)
            expected[f"{arm}_joint1"] = motion.Z_HOME

            motion.confirm_state(
                node,
                states,
                [expected[n] for n in names],
                cancelled,
                names=names
            )

            print(
                f"Z RECOVERY DONE: {arm}",
                flush=True
            )

        # Both Z axes must be HOME and all XY joints
        # must still match the initial recovery state.
        expected = dict(original)

        for arm in ("robot1", "robot2"):
            expected[f"{arm}_joint1"] = motion.Z_HOME

        motion.confirm_state(
            node,
            states,
            [expected[n] for n in names],
            cancelled,
            names=names
        )

        check_cancel(cancelled)

        print("BOTH Z HOME VERIFIED", flush=True)

        return {
            "executed": True,
            "z_recovered": True
        }

    finally:

        motion.configure_arm(previous_arm)

        if action is not None:
            action.destroy()

        if checker is not None:
            node.destroy_client(checker)

        for sub in resources:
            node.destroy_subscription(sub)
