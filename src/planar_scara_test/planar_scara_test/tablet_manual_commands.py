"""Manual tablet control through the existing desktop GUI."""

import math
import time
import uuid

from .tablet_hardware_guard import require_hardware_ready


class TabletManualCommands:

    OPS = (
        "plan",
        "execute",
        "plan_joints",
        "run_joints",
        "return_home",
        "gripper"
    )

    def __init__(self, commands):

        self.commands = commands
        self.window = commands.window
        self.plan = None
        self.sim_gripper = {1: "UNKNOWN", 2: "UNKNOWN"}
        self.hardware_gripper = {1: "UNKNOWN", 2: "UNKNOWN"}

    def snapshot(self):

        w = self.window

        if time.monotonic() - w.joint_time > 1.0:
            raise RuntimeError("Joint feedback is stale")

        q = tuple(
            float(w.joints[f"robot{arm}_joint{joint}"])
            for arm in (1, 2)
            for joint in (1, 2, 3)
        )

        if not all(math.isfinite(v) for v in q):
            raise RuntimeError("Invalid joint feedback")

        return q

    Z_HOME = 0.125579

    Z_BOTTOM = {
        "pawn":   0.0303956667,
        "rook":   0.0333956667,
        "knight": 0.0423956667,
        "bishop": 0.0473956667,
        "queen":  0.0533956667,
        "king":   0.0603956667,
    }

    def observe_z(self, d, q):

        trace = d.get("_z_trace")

        if trace is None:
            return

        offset = (d["arm"] - 1) * 3

        z, j2, j3 = q[offset:offset+3]

        trace["samples"] += 1
        trace["minimum"] = min(trace["minimum"], z)

        if z < trace["target"] - 0.001:
            trace["error"] = "Z exceeded calibrated depth"

        if z < self.Z_HOME - 0.001:

            if trace["xy"] is None:
                trace["xy"] = (j2, j3)

            elif any(
                abs(a-b) > math.radians(0.5)
                for a,b in zip(trace["xy"], (j2,j3))
            ):
                trace["error"] = "XY changed while Z was down"

        else:
            trace["xy"] = None

        if z >= self.Z_HOME - 0.0001:
            trace["at_bottom"] = False

        if abs(z - trace["target"]) <= 0.001:

            trace["bottom_seen"] = True

            if (
                trace.get("automatic")
                and not trace.get("at_bottom", False)
            ):

                trace["at_bottom"] = True
                count = trace.get("cycles", 0) + 1
                trace["cycles"] = count

                if count > 2:
                    trace["error"] = "Unexpected extra gripper cycle"
                    return

                state = "CLOSED" if count == 1 else "OPEN"

                if trace.get("hardware"):
                    return

                self.sim_gripper[d["arm"]] = state

                self.window.log(
                    f"SIM VIRTUAL GRIPPER | "
                    f"ROBOT {d['arm']} | {state}"
                )

    def verify_z(self, d, q):

        trace = d.get("_z_trace")

        if trace is None:
            return

        if trace["error"]:
            raise RuntimeError(trace["error"])

        if not trace["bottom_seen"]:
            raise RuntimeError("Calibrated Z bottom not observed")

        if trace.get("automatic"):
            if trace.get("cycles") != 2:
                raise RuntimeError("Both gripper cycles not observed")

            if trace.get("hardware"):
                name = f'robot{d["arm"]}'

                state = self.window.service(
                    name, "gripper_status"
                ).strip().upper()

                if state != "OPEN":
                    raise RuntimeError(
                        "Hardware release not confirmed"
                    )

                self.hardware_gripper[d["arm"]] = state

            elif self.sim_gripper[d["arm"]] != "OPEN":
                raise RuntimeError("Virtual release not confirmed")

        offset = (d["arm"] - 1) * 3

        if abs(q[offset] - self.Z_HOME) > 0.0001:
            raise RuntimeError("Z did not return HOME height")

        self.window.log(
            f"Z VERIFIED | ROBOT {d['arm']} | "
            f"EXPECTED={trace['target']*1000:.3f} mm | "
            f"OBSERVED={trace['minimum']*1000:.3f} mm"
        )

    def configure(self, d):

        w = self.window

        if d["arm"] not in (1, 2):
            raise RuntimeError("Invalid arm")

        arm = f'robot{d["arm"]}'

        w.mode.setCurrentText("Manual Test")
        w.test_arm.setCurrentText(arm)

        ik = d.get("ik", "cal")

        if ik not in ("raw", "cal"):
            raise RuntimeError("Invalid IK mode")

        w.ik_modes[arm].setCurrentText(
            "Raw IK" if ik == "raw" else "Calibrated IK"
        )

        w.motion_mode.setCurrentText(
            "Strict Final Angle"
            if d.get("strict", False)
            else "Allow Waypoints"
        )

        piece = d.get("piece", "hover")

        if piece not in (
            "hover", "pawn", "knight",
            "bishop", "rook", "queen", "king"
        ):
            raise RuntimeError("Invalid piece")

        w.test_piece.setCurrentText(
            "Hover only" if piece == "hover" else piece
        )

        w.test_z.setChecked(
            piece != "hover" and d.get("z", False)
        )

        automatic = d.get("gripper", False)

        if automatic and (
            piece == "hover" or not d.get("z", False)
        ):
            raise RuntimeError("Automatic gripper requires piece and Z")

        w.test_gripper.setChecked(automatic)
        w.test_home.setChecked(d.get("home", False))

        if "square" in d:

            square = d["square"]

            if (
                len(square) != 2
                or square[0] not in "abcdefgh"
                or square[1] not in "12345678"
            ):
                raise RuntimeError("Invalid square")

            w.test_square.setCurrentText(square)

        if "j2" in d and "j3" in d:

            j2 = float(d["j2"])
            j3 = float(d["j3"])

            if not (
                -145 <= j2 <= 145
                and -155 <= j3 <= 155
            ):
                raise RuntimeError("Joint limit exceeded")

            w.joint_targets[0].setValue(j2)
            w.joint_targets[1].setValue(j3)

    def execute(self, d):

        w = self.window
        c = self.commands
        op = d["op"]

        mode = w.execution.currentText()
        hardware = mode == "Hardware"

        if mode not in ("Simulation", "Hardware"):
            raise RuntimeError("Unsupported manual execution mode")


        if w.fault or w.cancelled or w.restarting:
            self.plan = None
            raise RuntimeError("System requires recovery")

        phase = d["_phase"]

        if phase == "manual_wait":

            if d.get("_z_trace") is not None:
                self.observe_z(d, self.snapshot())

            if w.running or w.busy or w.worker.active:
                return

            if d["_planning"]:

                if w.plan_result.text() != (
                    "Planning: valid route • no movement"
                ):
                    raise RuntimeError("Planning not confirmed")

                q = self.snapshot()

                if any(
                    abs(a-b) > 0.0001
                    for a, b in zip(q, d["_q"])
                ):
                    raise RuntimeError(
                        "Robot position changed during planning"
                    )

                token = uuid.uuid4().hex

                self.plan = {
                    "token": token,
                    "mode": w.execution.currentText(),
                    "sid": d["sid"],
                    "until": time.monotonic() + 30.0,
                    "q": q,
                    "request": {
                        k: v for k, v in d.items()
                        if not k.startswith("_")
                    }
                }

                c.finish(d, token=token)
                return

            q = self.snapshot()

            result = getattr(
                w, "tablet_motion_result", None
            )

            completed_at = getattr(
                w, "tablet_motion_completed_at", 0.0
            )

            if not isinstance(result, dict):
                raise RuntimeError("Missing worker result")

            if completed_at < d["_started"]:
                raise RuntimeError("Stale worker result")

            if result.get("executed") is not True:
                raise RuntimeError("Motion not confirmed")

            if w.execution.currentText() == "Hardware":
                if result.get("hardware_done") is not True:
                    raise RuntimeError("Hardware DONE not confirmed")

            actual = result.get("actual_final_rad")

            if not isinstance(actual, (list, tuple)):
                raise RuntimeError("Missing final joint feedback")

            if len(actual) != 3:
                raise RuntimeError("Invalid final joint feedback")

            if not all(math.isfinite(float(v)) for v in actual):
                raise RuntimeError("Non-finite worker feedback")

            arm = d["arm"]
            offset = (arm - 1) * 3

            live = q[offset:offset+3]

            tolerances = (
                0.0001,
                math.radians(0.5),
                math.radians(0.5)
            )

            def matches(a, b):
                return all(
                    abs(x-y) <= t
                    for x,y,t in zip(a,b,tolerances)
                )

            if not matches(live, actual):
                raise RuntimeError("Worker/live joint mismatch")

            other = (2 - arm) * 3

            if not matches(
                q[other:other+3],
                d["_before"][other:other+3]
            ):
                raise RuntimeError("Inactive arm position changed")

            if op == "return_home" or d.get("_home_after"):

                if not matches(
                    live,
                    (0.125579, math.pi/2, 0.0)
                ):
                    raise RuntimeError("HOME not confirmed")

            elif op == "run_joints":

                expected = (
                    d["_before"][offset],
                    math.radians(float(d["j2"])),
                    math.radians(float(d["j3"]))
                )

                if not matches(live, expected):
                    raise RuntimeError("Joint target mismatch")

            elif op == "execute":

                if abs(live[0] - 0.125579) > 0.0001:
                    raise RuntimeError("Z did not return up")

            self.verify_z(d, q)

            c.finish(d, verified=True)
            return

        if (
            w.running or w.busy
            or w.worker.active or c.owner
        ):
            raise RuntimeError("Robot system busy")

        q = self.snapshot()

        if hardware:
            ik = d.get("ik", "cal")

            if op in ("execute", "run_joints") and self.plan:
                ik = self.plan["request"].get("ik", "cal")

            require_hardware_ready(
                w, c.adapter.health, d.get("arm"), ik
            )

        if op == "gripper":

            arm = d.get("arm")
            action = d.get("action")

            if arm not in (1, 2):
                raise RuntimeError("Invalid gripper arm")

            if action not in ("open", "close"):
                raise RuntimeError("Invalid gripper action")

            self.plan = None

            state = (
                "OPEN" if action == "open"
                else "CLOSED"
            )

            if hardware:
                name = f"robot{arm}"
                self.hardware_gripper[arm] = "UNKNOWN"

                try:
                    w.service(name, f"gripper_{action}")

                    actual = w.service(
                        name, "gripper_status"
                    ).strip().upper()

                    if actual != state:
                        raise RuntimeError(
                            "Hardware gripper state mismatch"
                        )

                except Exception:
                    w.fail("Hardware gripper command failed")
                    raise

                self.hardware_gripper[arm] = actual

                w.log(
                    f"HARDWARE | ROBOT {arm} | "
                    f"GRIPPER {actual} ACK"
                )

                c.finish(d, grip=actual)
                return

            self.sim_gripper[arm] = state

            w.log(
                f"SIMULATION ONLY | ROBOT {arm} | "
                f"VIRTUAL GRIPPER {state}"
            )

            c.finish(d, grip=state)
            return

        if op in ("plan", "plan_joints"):

            self.plan = None
            self.configure(d)

            w.plan_result.setText("Planning: pending")

            d["_q"] = q
            d["_planning"] = True
            d["_phase"] = "manual_wait"

            w.manual_plan(
                joints=(op == "plan_joints"),
                execute=False
            )

        elif op in ("execute", "run_joints"):

            saved = self.plan
            self.plan = None

            if not saved:
                raise RuntimeError("Plan required")

            if (
                saved["token"] != d.get("token")
                or saved["sid"] != d["sid"]
                or time.monotonic() > saved["until"]
            ):
                raise RuntimeError("Plan expired or invalid")

            if saved.get("mode") != w.execution.currentText():
                raise RuntimeError("Execution mode changed. Plan again.")

            request = saved["request"]

            expected = (
                "plan" if op == "execute"
                else "plan_joints"
            )

            if request["op"] != expected:
                raise RuntimeError("Wrong plan type")

            if request["arm"] != d["arm"]:
                raise RuntimeError("Wrong arm")

            fields = (
                ("square",) if op == "execute"
                else ("j2", "j3")
            )

            for key in fields:
                if request[key] != d[key]:
                    raise RuntimeError("Target mismatch")

            if any(
                abs(a-b) > 0.0001
                for a, b in zip(q, saved["q"])
            ):
                raise RuntimeError(
                    "Robot position changed. Plan again."
                )

            self.configure(request)

            w.tablet_motion_result = None
            w.tablet_motion_completed_at = 0.0

            d["_started"] = time.monotonic()
            d["_before"] = q
            d["_home_after"] = request.get("home", False)

            piece = request.get("piece", "hover")

            if request.get("gripper", False):
                if hardware:
                    name = f'robot{d["arm"]}'

                    state = w.service(
                        name, "gripper_status"
                    ).strip().upper()

                    if state != "OPEN":
                        raise RuntimeError(
                            "Open hardware gripper before automatic test"
                        )

                    self.hardware_gripper[d["arm"]] = state

                elif self.sim_gripper[d["arm"]] != "OPEN":
                    raise RuntimeError(
                        "Open virtual gripper before automatic test"
                    )

            if (
                op == "execute"
                and request.get("z", False)
                and piece in self.Z_BOTTOM
            ):
                d["_z_trace"] = {
                    "target": self.Z_BOTTOM[piece],
                    "minimum": q[(d["arm"]-1)*3],
                    "samples": 0,
                    "bottom_seen": False,
                    "automatic": request.get("gripper", False),
                    "hardware": hardware,
                    "cycles": 0,
                    "at_bottom": False,
                    "xy": None,
                    "error": None
                }

            d["_planning"] = False
            d["_phase"] = "manual_wait"

            if op == "execute":
                w.manual_move(False)
            else:
                w.manual_plan(
                    joints=True,
                    execute=True,
                    hardware_health=(
                        c.adapter.health if hardware else None
                    )
                )

        elif op == "return_home":

            self.plan = None
            self.configure(d)

            w.tablet_motion_result = None
            w.tablet_motion_completed_at = 0.0

            d["_started"] = time.monotonic()
            d["_before"] = q

            d["_planning"] = False
            d["_phase"] = "manual_wait"

            w.manual_move(True)

        else:
            raise RuntimeError("Unsupported manual command")

        if not (w.running or w.busy or w.worker.active):
            raise RuntimeError("Desktop rejected request")
