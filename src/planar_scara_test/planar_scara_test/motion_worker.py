from .ros_executor import executor_for
import os
import queue
import math
import traceback

import numpy as np
import rclpy

from PyQt5.QtCore import QThread, pyqtSignal

from .cli import load, ik, raw_ik, run, LIM


class MotionWorker(QThread):

    completed = pyqtSignal(object)
    failed = pyqtSignal(str)
    message = pyqtSignal(str)

    def __init__(self, parent=None):

        super().__init__(parent)

        self.commands = queue.Queue(maxsize=1)
        self.active = False
        self.ready = False
        self.closing = False

    def submit(self, arm, target, mode, piece=None,
               ik_mode="CALIBRATED", strict=True, z_cycle=False, plan_only=False, joint_target=None, use_gripper=False):

        if not self.ready:
            raise RuntimeError("Motion worker not ready")

        if self.active or self.closing:
            raise RuntimeError("Motion worker busy")

        if arm not in ("robot1", "robot2"):
            raise ValueError("Invalid robot")

        self.active = True

        self.commands.put_nowait({
            "arm": arm,
            "target": target,
            "mode": mode,
            "piece": piece,
            "ik_mode": ik_mode,
            "strict": strict,
            "z_cycle": z_cycle,
            "use_gripper": use_gripper,
            "plan_only": plan_only,
            "joint_target": joint_target
        })

    def run(self):

        node = None

        try:

            node = rclpy.create_node(
                "chess_persistent_motion"
            )

            model, geometry = load()

            self.ready = True

            self.message.emit(
                "PERSISTENT MOTION WORKER READY"
            )

            while not self.closing and rclpy.ok():

                try:
                    command = self.commands.get(timeout=0.1)

                except queue.Empty:
                    rclpy.spin_once(node, timeout_sec=0.01, executor=executor_for(node))
                    continue

                if command is None:
                    break

                arm = command["arm"]
                target = command["target"]

                try:

                    os.environ["SCARA_BRIDGE_MODE"] = (
                        "HARDWARE"
                        if command["mode"] == "Hardware"
                        else "DRY_RUN"
                    )

                    os.environ["SCARA_FINAL_ANGLE"] = "1"

                    os.environ["SCARA_IK_MODE"] = (
                        command["ik_mode"]
                    )

                    os.environ["SCARA_STRICT_FINAL_ANGLE"] = (
                        "1" if command["strict"] else "0"
                    )

                    self.message.emit(
                        f"PLANNING: {arm} -> {target}"
                    )

                    if target == "recover_z":

                        if (
                            command["mode"] != "Simulation"
                            or command["plan_only"]
                            or command["use_gripper"]
                        ):
                            raise RuntimeError(
                                "Invalid Z recovery command"
                            )

                        from .z_recovery import recover_z

                        result = recover_z(node)

                        if result.get("z_recovered") is not True:
                            raise RuntimeError(
                                "Z recovery not verified"
                            )

                        self.active = False
                        self.completed.emit(result)
                        continue

                    surface_offset = 0.0
                    if command["joint_target"] is not None:
                        candidates = [np.radians(command["joint_target"])]
                        xy = None
                    elif target.startswith("bin:"):
                        if command["mode"] == "Hardware":
                            if os.environ.get("SCARA_SHARED_BIN_READY") != "1":
                                raise RuntimeError("Shared capture bin is not commissioned")
                        slot = int(target.split(":")[1])
                        if slot < 0:
                            raise ValueError("Invalid capture slot")
                        world = geometry.world(geometry.bin_local(arm, slot))
                        xy = world[:2]
                        surface_offset = float(world[2] - geometry.square("a1", 0)[2])
                        os.environ["SCARA_IK_MODE"] = "CALIBRATED"
                        candidates = ik(model, arm, xy)
                        self.message.emit(f"CAPTURE BIN {slot+1}: world XYZ {world.tolist()} m")
                    elif target == "home":

                        candidates = [
                            np.array([LIM, 0.0])
                        ]

                        xy = None

                    else:

                        xy = geometry.square(target, 0)[:2]

                        candidates = ik(
                            model, arm, xy
                        )

                    if not candidates:
                        raise RuntimeError(
                            f"No IK solution for {arm} {target}"
                        )

                    result = run(
                        arm,
                        candidates,
                        not command["plan_only"],
                        None,
                        target_xy=xy,
                        piece=command["piece"],
                        return_home=(target == "home"),
                        external_node=node,
                        compact=True,
                        z_cycle=(
                            command["z_cycle"]
                            and not target.startswith("bin:")
                        ),
                        use_gripper=(
                            command["use_gripper"]
                            and not target.startswith("bin:")
                        ),
                        surface_offset=(
                            0.0 if target.startswith("bin:")
                            else surface_offset
                        ),
                        drop_at_bin=target.startswith("bin:")
                    )

                    if command["plan_only"]:
                        self.active = False
                        self.completed.emit(result)
                        continue

                    if result.get("executed") is not True:
                        raise RuntimeError(
                            "Execution not confirmed"
                        )

                    if command["mode"] == "Hardware":
                        if result.get("hardware_done") is not True:
                            raise RuntimeError(
                                "Hardware DONE not confirmed"
                            )

                    self.active = False
                    self.completed.emit(result)

                except Exception as exc:

                    self.active = False

                    traceback.print_exc()

                    self.failed.emit(str(exc))

        except Exception as exc:

            self.active = False
            self.failed.emit(str(exc))

        finally:

            self.ready = False

            if node is not None:
                node.destroy_node()

    def shutdown(self):

        self.closing = True

        try:
            self.commands.put_nowait(None)
        except queue.Full:
            pass
