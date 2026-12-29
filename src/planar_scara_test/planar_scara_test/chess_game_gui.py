"""Desktop chess controller and ROS motion coordination."""

from .ros_executor import executor_for
import os
import sys
import math
import json
import time
import tempfile

import rclpy

from action_msgs.msg import GoalStatus, GoalStatusArray
from rclpy.qos import qos_profile_action_status_default
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from PyQt5 import QtCore, QtWidgets

from .chess_game_core import ChessGame, MotionStep
from .control_station_layout import build_control_station
from .legacy_scenarios import SCENARIOS
from .motion_worker import MotionWorker
from chess_brain_handover.core import chess



class Window(QtWidgets.QWidget):
    """Coordinate operator actions, chess game state, and ROS motion status."""

    def __init__(self, node):

        super().__init__()

        self.node = node
        self.game = ChessGame()

        self.running = False
        self.paused = False
        self.busy = False
        self.fault = False
        self.cancelled = False

        self.selected = None
        self.last_move = ""
        self.manual_target = None
        self.manual_active = False
        self.sequence = []
        self.arm = ""
        self.joints = {}
        self.joint_time = 0
        self.execution_mode = None
        self.promotion_pending = False
        self.restarting = False
        self.restart_arms = []

        self.cancel_pub = node.create_publisher(
            String, "/planar/cancel_execution", 10
        )

        self.joint_sub = node.create_subscription(
            JointState, "/joint_states",
            self.on_joints, 10
        )

        self.motion_generation = 0
        self.active_goals = set()
        self.stop_goals = set()
        self.stop_observed = False
        self.stop_worker_done = False
        self.sim_stopping = False
        self.status_sub = node.create_subscription(
            GoalStatusArray, "/execute_trajectory/_action/status",
            self.execution_status, qos_profile_action_status_default
        )
        self.worker = MotionWorker(self)
        self.worker.completed.connect(self.worker_finished)
        self.worker.failed.connect(self.worker_failed)
        self.worker.message.connect(self.log)

        self.ros_timer = QtCore.QTimer(self)
        self.ros_timer.timeout.connect(self.tick)
        self.ros_timer.start(30)

        build_control_station(self)
        self.refresh()
        self.worker.start()


    def submit_uci(self):
        adapter = getattr(self, "tablet_adapter", None)
        commands = getattr(adapter, "commands", None)
        
        if commands and commands.owner:
            self.log("Game controlled by tablet")
            return
        
        if not self.running or self.paused or self.busy or not self.game.human_turn():
            return
        uci = self.uci.text().strip().lower()
        if len(uci) == 4 and uci + self.promotion.currentData() in self.game.legal_moves():
            uci += self.promotion.currentData()
        if uci not in self.game.legal_moves():
            self.log("Illegal move: " + uci)
            return
        self.uci.clear()
        self.prepare_move(uci)

    def manual_probe(self):
        self.test_home.setChecked(True)
        self.manual_move(False)

    def selected_ik_mode(self, arm):
        if arm not in self.ik_modes:
            raise ValueError(f"Invalid arm: {arm}")

        return (
            "RAW"
            if self.ik_modes[arm].currentIndex() == 0
            else "CALIBRATED"
        )

    def manual_plan(self, joints=False, execute=False, hardware_health=None):
        if self.running or self.busy or self.fault or self.mode.currentText() != "Manual Test":
            return
        mode = self.execution.currentText()

        if mode not in ("Simulation", "Hardware"):
            self.log("Select Simulation or Hardware")
            return

        if mode == "Hardware" and execute:
            if not joints or hardware_health is None:
                self.log("Hardware joint execution requires verified readiness")
                return

            try:
                from .tablet_hardware_guard import require_hardware_ready

                arm_name = self.test_arm.currentText()

                if arm_name not in ("robot1", "robot2"):
                    raise RuntimeError("Invalid robot")

                require_hardware_ready(
                    self, hardware_health,
                    int(arm_name[-1]), "cal"
                )

                for name in ("robot1", "robot2"):
                    if abs(
                        self.joints[f"{name}_joint1"] - 0.125579
                    ) > 0.0001:
                        raise RuntimeError(
                            f"{name}: Z must be at HOME height"
                        )

            except Exception as exc:
                self.log("JOINT EXECUTION BLOCKED: " + str(exc))
                return

        if mode == "Hardware":
            arm = self.test_arm.currentText()

            if self.selected_ik_mode(arm) != "CALIBRATED":
                self.log("Hardware planning requires Calibrated IK")
                return
        self.manual_active = True
        self.running = self.busy = True
        self.cancelled = False
        self.execution_mode = mode
        self.arm = self.test_arm.currentText()
        self.sequence = []
        self.current_step = MotionStep("joints" if joints else self.test_square.currentText())
        value = self.test_piece.currentText()
        piece = value if value != "Hover only" and not joints else None
        self.plan_result.setText("Planning: checking MoveIt route")
        try:
            self.worker.submit(self.arm, "joints" if joints else self.test_square.currentText(),
                               mode if execute else "Simulation", piece,
                               ik_mode=self.selected_ik_mode(self.arm),
                               strict=(self.motion_mode.currentIndex() == 0) if mode != "Hardware" else False,
                               z_cycle=bool(piece and self.test_z.isChecked()),
                               plan_only=not execute,
                               joint_target=[w.value() for w in self.joint_targets] if joints else None)
        except Exception as exc:
            self.fail(str(exc))

    def confirm_promotion(self):
        if not getattr(self, "promotion_pending", False) or self.fault or not self.running:
            return
        self.promotion_pending = False
        self.operator.setEnabled(False)
        self.log("Simulated promotion replacement confirmed")
        self.run_step()

    def log(self, message):

        self.logs.appendPlainText(str(message))
        self.status.setText(str(message))


    def on_joints(self, msg):

        self.joints = dict(zip(msg.name, msg.position))
        self.joint_time = time.monotonic()


    def at_home(self):

        previous = self.joint_time
        deadline = time.monotonic() + 3.0

        while time.monotonic() < deadline:

            rclpy.spin_once(
                self.node, timeout_sec=0.05
            , executor=executor_for(self.node))

            if self.joint_time > previous:
                break

        else:
            self.log("HOME CHECK: No fresh joint states")
            return False

        for arm in ("robot1", "robot2"):

            j1 = self.joints.get(arm + "_joint1")
            j2 = self.joints.get(arm + "_joint2")
            j3 = self.joints.get(arm + "_joint3")

            if any(v is None for v in (j1,j2,j3)):
                return False

            if not all(math.isfinite(v) for v in (j1,j2,j3)):
                return False

            self.logs.appendPlainText(
                f"HOME {arm}: "
                f"J2={math.degrees(j2):.3f}, "
                f"J3={math.degrees(j3):.3f}"
            )

            if abs(j1 - 0.125579) > 0.0001:
                return False

            if abs(j2 - math.pi / 2) > math.radians(0.5):
                return False

            if abs(j3) > math.radians(0.5):
                return False

        return True


    def service(self, arm, name):

        client = self.node.create_client(
            Trigger, f"/{arm}/arduino/{name}"
        )

        try:
            if not client.wait_for_service(timeout_sec=3):
                raise RuntimeError(
                    f"{arm}: {name} unavailable"
                )

            future = client.call_async(Trigger.Request())

            rclpy.spin_until_future_complete(
                self.node, future, timeout_sec=8
            , executor=executor_for(self.node))

            if not future.done():
                raise RuntimeError(
                    f"{arm}: {name} timeout"
                )

            response = future.result()

            if response is None or not response.success:
                raise RuntimeError(
                    f"{arm}: {name} failed"
                )

            return response.message

        finally:
            self.node.destroy_client(client)


    def check_hardware_home(self):

        for arm in ("robot1", "robot2"):

            info = json.loads(
                self.service(arm, "motion_status")
            )

            if not info["serial"]:
                raise RuntimeError(
                    f"{arm}: hardware not connected"
                )

            if info.get("busy") is not False or info.get("cancelled") is not False:
                raise RuntimeError(f"{arm}: hardware not idle")
            if not info["home"] or not info["enabled"]:
                raise RuntimeError(
                    f"{arm}: not initialized"
                )

            pos = info.get("position")
            if (not isinstance(pos, (list, tuple)) or len(pos) != 3
                    or not all(type(x) in (int, float) and math.isfinite(x) for x in pos)
                    or max(abs(x) for x in pos) > 1):
                raise RuntimeError(f"{arm}: not at logical HOME")


    def _initialize_hardware_impl(self, confirmed=False):

        states = {}

        for arm in ("robot1", "robot2"):

            states[arm] = json.loads(
                self.service(arm, "motion_status")
            )

            if not states[arm]["serial"]:
                raise RuntimeError(
                    f"{arm}: serial disconnected"
                )

            position = states[arm].get("position")

            if (
                not isinstance(position, (list, tuple))
                or len(position) != 3
                or not all(
                    type(x) in (int, float)
                    and __import__("math").isfinite(x)
                    for x in position
                )
            ):
                raise RuntimeError(f"{arm}: invalid motor counters")

            if states[arm].get("busy") is not False:
                raise RuntimeError(f"{arm}: hardware busy")

            if max(abs(x) for x in position) > 1:
                raise RuntimeError(
                    f"{arm}: not at logical HOME"
                )

            if states[arm]["enabled"] and not states[arm]["home"]:
                raise RuntimeError(
                    f"{arm}: inconsistent bridge state"
                )

        if (
            not all(s["home"] for s in states.values())
            and confirmed is not True
        ):

            answer = QtWidgets.QMessageBox.question(
                self,
                "Initial Home",
                "Confirm both physical arms are at HOME "
                "and the workspace is clear.\n"
                "SET_HOME will initialize motor counters.",
                QtWidgets.QMessageBox.Yes |
                QtWidgets.QMessageBox.No,
                QtWidgets.QMessageBox.No
            )

            if answer != QtWidgets.QMessageBox.Yes:
                return False

        for arm, info in states.items():

            if not info["home"]:
                self.service(arm, "set_home")
                self.log(f"{arm}: Automatic SET_HOME + ENABLE")

            elif not info["enabled"]:
                self.service(arm, "enable")

        self.check_hardware_home()

        return True

    def initialize_hardware(self, confirmed=False):
        try:
            return self._initialize_hardware_impl(
                confirmed=confirmed
            )

        except Exception as exc:
            self.fault = True
            self.cancelled = True
            self.running = False

            self.log(
                "HARDWARE HOME FAILED: " + str(exc)
            )

            failures = []

            for arm in ("robot1", "robot2"):
                try:
                    self.service(arm, "stop")
                    self.log(
                        f"{arm}: STOP acknowledged"
                    )

                except Exception as stop_exc:
                    failures.append(arm)
                    self.log(
                        f"{arm}: STOP UNVERIFIED: {stop_exc}"
                    )

            if failures:
                self.log(
                    "PHYSICAL STOP REQUIRED: "
                    + ", ".join(failures)
                )

            self.log(
                "Both arms require physical HOME verification"
            )

            raise


    def start(self, *, hardware_confirmed=False):

        if self.mode.currentText() == "Manual Test":
            self.manual_move(False)
            return


        if self.running or self.busy:
            return

        if self.fault:
            self.log("Fault latched. Reconcile arms and restart.")
            return

        self.execution_mode = self.execution.currentText()

        self.ros_timer.stop()

        try:

            if self.execution_mode != "Game Only":

                if not self.at_home():
                    raise RuntimeError(
                        "START BLOCKED: both arms must be at HOME"
                    )

            if self.execution_mode == "Hardware":

                if self.scenario.currentText() != "Standard game":
                    raise RuntimeError("Hardware requires standard initial board")
                if not self.initialize_hardware(confirmed=hardware_confirmed):
                    self.log("Start cancelled")
                    return

            mode = {
                "Human vs AI": "human_vs_ai",
                "AI vs AI": "ai_vs_ai",
                "Human vs Human": "human_vs_human"
            }[self.mode.currentText()]

            self.game.start(
                mode,
                self.white_level.currentText(),
                self.black_level.currentText(),
                human_color=chess.WHITE if self.human.currentIndex() == 0 else chess.BLACK,
                fen=SCENARIOS[self.scenario.currentText()]
            )

            self.running = True
            if self.execution_mode == "Simulation" and getattr(self, "tablet_adapter", None):
                self.tablet_adapter.commands.manual.sim_gripper = {1: "OPEN", 2: "OPEN"}
            self.paused = False
            self.cancelled = False
            self.selected = None
            self.last_move = ""

            self.history.clear()
            self.node.capture_markers = {}

            for box in (
                self.mode, self.execution,
                self.white_level, self.black_level
            ):
                box.setEnabled(False)

            self.log("GAME STARTED")
            self.refresh()

        except Exception as exc:

            if self.execution_mode == "Hardware":
                self.fault = True

            self.log("START ERROR: " + str(exc))

        finally:
            self.ros_timer.start(30)

        if self.running:
            self.schedule_step(300, self.next_turn)


    def refresh(self):
        manual = self.mode.currentText() == "Manual Test"
        human_ready = self.running and not self.paused and not self.busy and not self.fault and self.game.human_turn()
        self.board_view.interactive = (manual and not self.busy and not self.fault) or human_ready
        fen = "8/8/8/8/8/8/8/8" if manual else self.game.board.fen()
        legal_targets = set()
        capture_targets = set()

        if human_ready and not manual and self.selected:

            for move in self.game.board.legal_moves:

                uci = move.uci()

                if uci[:2] != self.selected:
                    continue

                target = uci[2:4]

                legal_targets.add(target)

                if self.game.board.is_capture(move):
                    capture_targets.add(target)

        self.board_view.set_position(
            fen,
            self.manual_target if manual else self.selected,
            self.flip.isChecked(),
            self.last_move,
            legal_targets=legal_targets,
            capture_targets=capture_targets
        )
        self.white_status.setText("ROBOT 1 — WHITE" + ("  |  ACTIVE TURN" if self.game.board.turn else ""))
        self.black_status.setText("ROBOT 2 — BLACK" + ("  |  ACTIVE TURN" if not self.game.board.turn else ""))
        self.turn.setText("Confirmed board • " + self.game.side().title() + " to move")
        self.bin_label.setText("Capture bins: robot1 %d • robot2 %d" %
                               (self.game.bin_counts["robot1"], self.game.bin_counts["robot2"]))
        pending = self.game.pending
        self.pending_label.setText("Pending: " + pending.uci.upper() if pending else "No pending move")
        self.uci.setEnabled(human_ready)
        self.submit.setEnabled(human_ready)

    def change_mode(self, *_):
        manual = self.mode.currentText() == "Manual Test"
        self.manual_panel.setEnabled(manual)
        self.manual_target = None
        self.selected = None
        self.description.setText({
            "Game Only":"Local chess and Stockfish, no motion.",
            "Simulation":"MoveIt collision-checked XYZ and simulated capture-bin transport.",
            "Hardware":"Existing Mega/UNO trajectory integration. Automatic capture and promotion are blocked until the gripper is commissioned."
        }[self.execution.currentText()])
        if self.execution.currentText() == "Hardware":
            self.scenario.setCurrentText("Standard game")
        self.refresh()

    def update_z_controls(self, arm):
        self.test_z.setEnabled(arm in ("robot1", "robot2"))

    def manual_move(self, home=False):
        self.tablet_motion_result = None
        self.tablet_motion_completed_at = 0.0

        if self.running or self.busy or self.fault:
            self.log("Cannot execute: busy or fault latched")
            return

        mode = self.execution.currentText()

        if mode not in ("Simulation", "Hardware"):
            self.log("Select Simulation or Hardware")
            return

        self.execution_mode = mode

        if mode == "Hardware":

            # Preserve independent IK selections.

            self.ros_timer.stop()

            try:

                states = {}

                for arm in ("robot1", "robot2"):

                    states[arm] = json.loads(
                        self.service(arm, "motion_status")
                    )

                    if not states[arm]["serial"]:
                        raise RuntimeError(
                            f"{arm}: serial disconnected"
                        )

                if not all(
                    info["home"] and info["enabled"]
                    for info in states.values()
                ):

                    if not self.at_home():
                        raise RuntimeError(
                            "Initialization requires both arms at HOME"
                        )

                    if not self.initialize_hardware():
                        self.log("Hardware initialization cancelled")
                        return

                else:

                    from .combined_motion import steps

                    previous = self.joint_time
                    deadline = time.monotonic() + 3.0

                    while time.monotonic() < deadline:

                        rclpy.spin_once(
                            self.node,
                            timeout_sec=0.05,
                            executor=executor_for(self.node)
                        )

                        if self.joint_time > previous:
                            break

                    else:
                        raise RuntimeError("No fresh joint states")

                    for arm, info in states.items():

                        point = [
                            self.joints[f"{arm}_joint{i}"]
                            for i in (1, 2, 3)
                        ]

                        expected = steps(point)

                        if max(
                            abs(a-b)
                            for a,b in zip(
                                expected, info["position"]
                            )
                        ) > 1:
                            raise RuntimeError(
                                f"{arm}: simulation/hardware mismatch"
                            )

                self.log("MANUAL HARDWARE READY")

            except Exception as exc:

                self.fault = True
                self.log("HARDWARE BLOCKED: " + str(exc))
                return

            finally:

                self.ros_timer.start(30)

        self.arm = self.test_arm.currentText()
        self.manual_active = True
        self.cancelled = False
        self.running = True
        self.busy = True

        self.sequence = (
            ["home"] if home
            else [self.test_square.currentText()]
        )

        self.manual_gripper_pause = False

        full_gripper_test = (
            not home
            and mode == "Hardware"
            and self.test_z.isChecked()
            and self.test_gripper.isChecked()
            and self.test_piece.currentText() != "Hover only"
        )

        virtual_gripper_test = (
            not home
            and mode == "Simulation"
            and self.test_z.isChecked()
            and self.test_gripper.isChecked()
            and self.test_piece.currentText() != "Hover only"
        )

        if virtual_gripper_test:
            square = self.test_square.currentText()
            self.sequence = [square, square]
            self.manual_gripper_pause = True
            self.log("SIMULATION VIRTUAL PICK / PLACE TEST")

        if full_gripper_test:

            self.ros_timer.stop()

            try:
                state = self.service(
                    self.arm, "gripper_status"
                )

                if state not in ("OPEN", "UNKNOWN"):
                    raise RuntimeError(
                        "Gripper must be empty before test"
                    )

            except Exception as exc:
                self.manual_active = False
                self.running = False
                self.busy = False
                self.log("GRIPPER TEST BLOCKED: " + str(exc))
                self.refresh()
                return

            finally:
                self.ros_timer.start(30)

            square = self.test_square.currentText()

            self.sequence = [square, square]

            self.manual_gripper_pause = True

            self.log(
                "FULL GRIPPER TEST: PICK -> LIFT -> PLACE -> LIFT"
            )

        if not home and self.test_home.isChecked():
            self.sequence.append("home")

        self.mode.setEnabled(False)
        self.execution.setEnabled(False)

        self.run_step()

    def click_square(self, square):

        adapter = getattr(self, "tablet_adapter", None)
        commands = getattr(adapter, "commands", None)
        
        if commands and commands.owner:
            self.log("Game controlled by tablet")
            return
        
        if self.mode.currentText() == "Manual Test":

            if self.busy:
                return

            self.manual_target = square
            self.test_square.setCurrentText(square)
            self.node.arm = self.test_arm.currentText()
            self.node.select(square)
            self.refresh()
            return


        if not self.running or self.paused or self.busy:
            return

        if not self.game.human_turn():
            return

        legal = self.game.legal_moves()

        if any(m.startswith(square) for m in legal):
            self.selected = square
            self.refresh()
            return

        if not self.selected:
            return

        uci = self.selected + square

        choices = [m for m in legal if m.startswith(uci)]

        if not choices:
            self.selected = None
            self.refresh()
            return

        if len(choices) > 1:

            piece, ok = QtWidgets.QInputDialog.getItem(
                self, "Promotion", "Select piece",
                ["Queen", "Rook", "Bishop", "Knight"],
                0, False
            )

            if not ok:
                return

            uci += {
                "Queen": "q",
                "Rook": "r",
                "Bishop": "b",
                "Knight": "n"
            }[piece]

        else:
            uci = choices[0]

        self.selected = None
        self.refresh()
        self.prepare_move(uci)


    def next_turn(self):

        if not self.running or self.paused or self.busy:
            return

        commands = getattr(getattr(self, "tablet_adapter", None), "commands", None)
        tablet_owned = bool(commands and commands.owner)
        board = self.game.board
        game_over = (board.is_game_over(claim_draw=False) or board.is_repetition(3) or board.is_fifty_moves()) if tablet_owned else board.is_game_over(claim_draw=True)
        if game_over:
            self.log(
                "GAME OVER: " +
                self.game.board.result(claim_draw=True)
            )
            self.end_game()
            return

        if self.game.human_turn():
            self.log(self.game.side().upper() + " — Your turn")
            self.refresh()
            return

        adapter = getattr(self, "tablet_adapter", None)
        commands = getattr(adapter, "commands", None)
        
        if commands and commands.owner:
            self.refresh()
            return
        
        self.prepare_move()


    def prepare_move(self, uci=None):

        if self.busy or not self.running:
            return

        self.busy = True

        try:

            plan = self.game.prepare(uci)
            self.arm = self.game.robot()
            self.sequence = self.game.motion_sequence()
            if self.execution_mode == "Hardware":
                import os

                if plan.promotion:
                    raise RuntimeError("Physical promotion is not commissioned")

                if plan.captured:
                    if os.environ.get("SCARA_SHARED_BIN_READY") != "1":
                        raise RuntimeError("Shared capture bin is not commissioned")

                    if self.selected_ik_mode(self.arm) != "CALIBRATED":
                        raise RuntimeError("Capture requires Calibrated IK")

                    if os.environ.get("SCARA_ENABLE_BOTH_Z") != "1":
                        raise RuntimeError("Hardware Z is not enabled")

                    from . import cli as capture_cli

                    capture_model, capture_geometry = capture_cli.load()

                    for capture_step in self.sequence:
                        if capture_step.target == "home":
                            continue

                        if capture_step.target.startswith("bin:"):
                            slot = int(capture_step.target.split(":")[1])

                            world = capture_geometry.world(
                                capture_geometry.bin_local(self.arm, slot)
                            )

                            xy = world[:2]

                        else:
                            xy = capture_geometry.square(
                                capture_step.target, 0
                            )[:2]

                        if not capture_cli.ik(
                            capture_model, self.arm, xy
                        ):
                            raise RuntimeError(
                                f"Capture IK unavailable: {capture_step.target}"
                            )
            if self.execution_mode == "Simulation":
                for step in self.sequence:
                    if step.target.startswith("bin:"):
                        self.node.g.bin_local(self.arm, int(step.target.split(":")[1]))

            self.log(
                f"{self.arm.upper()} | "
                f"{plan.piece} | {plan.uci.upper()}"
            )

            if plan.captured:
                self.log(f"Capture {plan.captured} at {plan.capture_sq}: remove before attacker moves")

            if plan.promotion:
                self.log("Promotion: operator confirmation in simulation")

            if self.execution_mode == "Game Only":
                self.sequence = []
                self.schedule_step(250, self.commit)
                return

            if not self.at_home():
                raise RuntimeError(
                    "Both arms must be at HOME before a new turn"
                )

            if self.execution_mode == "Hardware":
                self.ros_timer.stop()
                try:
                    self.check_hardware_home()
                finally:
                    self.ros_timer.start(30)

            self.refresh()
            self.run_step()

        except Exception as exc:
            self.fail(str(exc))


    def run_step(self):

        if self.cancelled or not self.running:
            self.fail("Motion sequence cancelled")
            return

        if not self.sequence:

            if self.manual_active:
                self.manual_active = False
                self.running = False
                self.busy = False
                self.mode.setEnabled(True)
                self.execution.setEnabled(True)
                self.log("MANUAL TEST DONE")
                self.refresh()
                return

            self.commit()
            return

        if (
            self.manual_active
            and getattr(self, "manual_gripper_pause", False)
            and getattr(self, "manual_gripper_waiting", False)
        ):
            self.manual_gripper_pause = False
            self.manual_gripper_waiting = False

            self.log("PICK COMPLETE - HOLDING FOR 2 SECONDS")

            self.schedule_step(2000, self.run_step)
            return

        if (
            self.manual_active
            and getattr(self, "manual_gripper_pause", False)
        ):
            self.manual_gripper_waiting = True
        else:
            self.manual_gripper_waiting = False

        step = self.sequence.pop(0)
        if isinstance(step, MotionStep):
            target = step.target
            self.current_step = step
            if step.operation == "operator":
                self.promotion_pending = True
                self.operator.setEnabled(True)
                self.log(f"Confirm simulated promotion at {target.upper()} to {step.piece}")
                return
        else:
            target = step
            self.current_step = MotionStep(target)

        ik_mode = self.selected_ik_mode(self.arm)

        strict = (
            self.motion_mode.currentIndex() == 0
        )

        self.logs.appendPlainText(
            f"{self.arm.upper()} | IK={ik_mode} | STRICT={strict}"
        )


        if target != "home" and not target.startswith("bin:"):
            self.node.arm = self.arm
            self.node.select(target)

            if self.manual_active:
                self.manual_target = target
                self.refresh()

        self.log(
            f"{self.arm.upper()} -> {target.upper()}"
        )

        piece = None

        if self.manual_active:
            value = self.test_piece.currentText()

            if value != "Hover only":
                piece = value

        elif target != "home":
            piece = self.current_step.piece

        self.plan_result.setText("Planning: " + self.current_step.operation + " " + target.upper())
        self.log(f"STEP {self.current_step.operation.upper()}: {target} | piece={piece or '-'}")

        try:
            self.worker.submit(
                self.arm,
                target,
                self.execution_mode,
                piece,
                ik_mode=ik_mode,
                strict=strict,
                use_gripper=(
                    self.execution_mode == "Hardware"
                    and target != "home"
                    and piece is not None
                    and (
                        not self.manual_active
                        or (
                            self.test_gripper.isChecked()
                            and self.test_z.isChecked()
                        )
                    )
                ),
                z_cycle=(
                    self.arm in ("robot1", "robot2")
                    and target != "home"
                    and piece is not None
                    and (
                        not self.manual_active
                        or self.test_z.isChecked()
                    )
                )
            )

        except Exception as exc:
            self.fail(str(exc))



    def restart_game(self, confirmed=False):
        if self.restarting:
            return

        if (
            self.busy or self.worker.active
            or self.sim_stopping or self.active_goals
        ):
            if confirmed:
                return
            QtWidgets.QMessageBox.warning(
                self, "Restart unavailable",
                "Wait for the current motion to finish, or use Stop mode."
            )
            return

        if self.fault:
            QtWidgets.QMessageBox.warning(
                self, "Restart blocked",
                "A motion fault is latched. Inspect and reconcile the robot before restarting."
            )
            return

        mode = self.execution_mode or self.execution.currentText()
        if mode not in ("Game Only", "Simulation", "Hardware"):
            mode = self.execution.currentText()

        message = (
            "Start a new game without closing the GUI?\n\n"
            "Make sure no gripper is holding a piece.\n"
            "For a physical game, restore the chess pieces to their starting squares "
            "before starting the next game."
        )
        if not confirmed and QtWidgets.QMessageBox.question(
            self, "Restart / New Game", message,
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
            QtWidgets.QMessageBox.No
        ) != QtWidgets.QMessageBox.Yes:
            return

        self.restarting = True
        self.restart_arms = []
        self.paused = True
        self.cancelled = False

        if mode == "Game Only":
            self.finish_restart()
            return

        self.execution_mode = mode
        self.restart_arms = ["robot1", "robot2"]
        self.running = False
        self.busy = True
        self.log("RESTART: returning both arms to HOME")

        if mode == "Simulation":

            self.log("RESTART: verifying both Z axes")

            try:
                self.worker.submit(
                    "robot1",
                    "recover_z",
                    "Simulation",
                    ik_mode="CALIBRATED",
                    strict=False,
                    z_cycle=False
                )
            except Exception as exc:
                self.restart_failed(str(exc))

            return

        self.restart_next_arm()

    def restart_next_arm(self):
        if not self.restarting:
            return

        if not self.restart_arms:
            try:
                if not self.at_home():
                    raise RuntimeError("Joint states do not confirm both arms at HOME")

                if self.execution_mode == "Hardware":
                    self.ros_timer.stop()
                    try:
                        self.check_hardware_home()
                    finally:
                        self.ros_timer.start(30)

                self.finish_restart()
            except Exception as exc:
                self.restart_failed(str(exc))
            return

        self.arm = self.restart_arms.pop(0)
        self.log(f"RESTART: {self.arm} -> HOME")

        try:
            self.worker.submit(
                self.arm,
                "home",
                self.execution_mode,
                ik_mode="CALIBRATED",
                strict=False,
                z_cycle=False
            )
        except Exception as exc:
            self.restart_failed(str(exc))

    def finish_restart(self):
        try:
            self.game.close()
            self.game = ChessGame()
            self.running = False
            self.busy = False
            self.paused = False
            self.cancelled = False
            self.manual_active = False
            self.promotion_pending = False
            self.sequence = []
            self.selected = None
            self.manual_target = None
            self.last_move = ""
            self.arm = ""
            self.restart_arms = []
            self.restarting = False
            self.execution_mode = None
            self.node.capture_markers = {}
            self.history.clear()
            self.uci.clear()
            self.operator.setEnabled(False)

            for box in (
                self.mode, self.execution, self.human,
                self.white_level, self.black_level
            ):
                box.setEnabled(True)

            self.refresh()
            self.log("RESTART COMPLETE — select a mode and press Start")
        except Exception as exc:
            self.restart_failed(str(exc))

    def restart_failed(self, reason):
        self.restarting = False
        self.restart_arms = []
        self.running = False
        self.busy = False
        self.fault = True
        self.cancelled = True
        self.log("RESTART BLOCKED: " + str(reason))
        self.refresh()

    def worker_finished(self, result):
        self.tablet_motion_result = dict(result)
        self.tablet_motion_completed_at = time.monotonic()

        if self.restarting:
            if not result.get('executed', False):
                self.restart_failed('HOME execution not confirmed')
                return
            if self.execution_mode == 'Hardware' and not result.get('hardware_done', False):
                self.restart_failed('Hardware HOME DONE not confirmed')
                return
            self.schedule_step(150, self.restart_next_arm)
            return

        if self.sim_stopping:
            self.stop_worker_done = True
            self.stop_observed = True
            return
        if self.cancelled or not self.running:
            self.busy = False
            return

        if not result.get("executed", False):
            self.plan_result.setText("Planning: valid route • no movement")
            self.manual_active = self.running = self.busy = False
            self.log("PLAN ONLY DONE")
            self.refresh()
            return

        self.execution_result.setText("Execution: trajectory completed")
        self.log(f"{self.arm.upper()} - XYZ DONE")
        if self.execution_mode == "Simulation" and getattr(self, "current_step", None):
            step = self.current_step
            if not self.manual_active and step.operation in ("pick", "place", "drop"):
                adapter = getattr(self, "tablet_adapter", None)
                if adapter:
                    arm_id = 1 if self.arm == "robot1" else 2
                    state = "CLOSED" if step.operation == "pick" else "OPEN"
                    adapter.commands.manual.sim_gripper[arm_id] = state
                    self.log(f"SIM VIRTUAL GRIPPER | {self.arm} | {state}")
            if step.operation == "drop":
                self.log(f"SIMULATED RELEASE: {step.piece} into {step.target}")
                slot = int(step.target.split(":")[1])
                self.node.capture_markers[(self.arm, slot)] = step.piece

        if result.get("actual_final_rad"):
            self.logs.appendPlainText(
                "Final joints: " +
                str(result["actual_final_rad"])
            )

        self.schedule_step(
            150, self.run_step
        )


    def schedule_step(self, delay, callback):
        generation = self.motion_generation
        QtCore.QTimer.singleShot(delay, lambda: callback() if generation == self.motion_generation else None)

    def execution_status(self, message):
        active = set()
        for goal in message.status_list:
            uid = bytes(goal.goal_info.goal_id.uuid)
            if goal.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING):
                active.add(uid)
                if self.sim_stopping:
                    self.stop_goals.add(uid)
            elif self.sim_stopping and uid in self.stop_goals:
                if goal.status in (
                    GoalStatus.STATUS_CANCELED,
                    GoalStatus.STATUS_SUCCEEDED,
                    GoalStatus.STATUS_ABORTED
                ):
                    self.stop_goals.remove(uid)
                    self.stop_observed = True
                else:
                    self.sim_stopping = False
                    self.fail("MoveIt goal did not complete or cancel cleanly")
        self.active_goals = active

    def worker_failed(self, reason):
        if self.sim_stopping and reason == "Execution cancelled":
            self.stop_worker_done = True
            if not self.active_goals and not self.stop_goals:
                self.stop_observed = True
            return
        self.sim_stopping = False

        if self.restarting:
            self.restart_failed(reason)
            return

        self.busy = False
        self.fail(reason)


    def commit(self):

        if self.cancelled or not self.running or self.fault:
            return

        try:

            if self.execution_mode != "Game Only":

                if not self.at_home():
                    raise RuntimeError(
                        "Return HOME not confirmed"
                    )

            record = self.game.commit()

            self.last_move = record["uci"]

            self.history.addItem(
                f"{len(self.game.history)}. "
                f"{record['robot']} | "
                f"{record['san']} | "
                f"{record['uci'].upper()}"
            )

            self.log("Virtual move committed" if self.execution_mode != "Simulation" else "Simulated move committed")

            self.busy = False
            self.refresh()

            self.schedule_step(400, self.next_turn)

        except Exception as exc:
            self.fail(str(exc))


    def pause(self):

        if self.running:
            self.paused = True
            self.log("PAUSE — after current turn finishes")


    def resume(self):

        if self.running and not self.fault:

            self.paused = False
            self.log("RESUMED")

            if not self.busy:
                self.next_turn()


    def end_game(self):

        self.running = False
        self.busy = False
        self.game.close()
        self.promotion_pending = False
        self.operator.setEnabled(False)
        self.refresh()

        for box in (
            self.mode, self.execution,
            self.white_level, self.black_level
        ):
            box.setEnabled(True)


    def fail(self, reason):

        self.game.fail()
        self.promotion_pending = False
        self.operator.setEnabled(False)
        self.fault = True
        self.cancelled = True
        self.running = False

        self.log("BLOCKED: " + reason)
        self.refresh()

        if self.worker.active:
            self.cancel_pub.publish(String(data="CANCEL"))
        else:
            self.busy = False


    def stop(self):
        self.motion_generation += 1
        if self.sim_stopping:
            return
        if self.execution_mode == "Simulation" and not self.fault:
            self.restarting = False
            self.restart_arms = []
            self.cancelled = True
            self.end_game()
            self.stop_goals = set(self.active_goals)
            self.stop_worker_done = not self.worker.active
            self.stop_observed = self.stop_worker_done
            self.sim_stopping = self.busy = bool(self.worker.active or self.stop_goals)
            if self.sim_stopping:
                self.stop_deadline = time.monotonic() + 15
                self.cancel_pub.publish(String(data="CANCEL"))
            return

        if self.restarting:

            if self.execution_mode == "Simulation":

                self.restart_failed(
                    "Operator stopped HOME recovery"
                )

                if self.worker.active:

                    self.busy = True

                    self.cancel_pub.publish(
                        String(data="CANCEL")
                    )

                return

            self.log('Restart in progress; use the software motion stop for emergencies')
            return

        if self.busy and self.execution_mode != "Game Only":

            self.fail("Operator requested STOP")

        else:

            self.cancelled = True
            self.end_game()
            self.log("GAME STOPPED")


    def tick(self):
        if self.sim_stopping:
            if (
                not self.worker.active
                and self.stop_worker_done
                and not self.active_goals
                and not self.stop_goals
                and self.stop_observed
            ):
                self.sim_stopping = self.busy = False
                self.manual_active = False
                self.log("STOP COMPLETE: Restart available")
            elif time.monotonic() >= self.stop_deadline:
                self.sim_stopping = False
                self.fail("Simulation cancellation could not be verified")

        self.restart_button.setEnabled(
            not self.restarting and not self.busy and not self.worker.active
            and not self.fault
        )

        configurable = not self.running and not self.busy
        for combo in self.ik_modes.values():
            combo.setEnabled(
                configurable
                and not self.worker.active
                and not self.restarting
                and not self.fault
            )
        self.motion_mode.setEnabled(configurable)
        for widget in (self.mode, self.execution, self.human, self.scenario, self.white_level,
                       self.black_level, self.test_execute, self.test_return, self.test_plan,
                       self.test_probe, self.joint_plan, self.joint_run, self.start_button):
            widget.setEnabled(configurable and not self.fault)
        self.scenario.setEnabled(configurable and self.execution.currentText() != "Hardware")
        manual = configurable and self.mode.currentText() == "Manual Test" and not self.fault
        self.manual_panel.setEnabled(manual)
        self.joint_plan.setEnabled(manual and self.execution.currentText() in ("Simulation", "Hardware"))
        self.joint_run.setEnabled(manual and self.execution.currentText() == "Simulation")
        self.pause_button.setEnabled(self.running and not self.paused)
        self.resume_button.setEnabled(self.running and self.paused and not self.fault)
        self.submit.setEnabled(self.running and not self.paused and not self.busy and not self.fault and self.game.human_turn())
        self.uci.setEnabled(self.submit.isEnabled())
        if self.joints:
            lines = []
            for arm in ("robot1", "robot2"):
                vals = [self.joints.get(f"{arm}_joint{i}", float("nan")) for i in (1,2,3)]
                lines.append(f"{arm}: Z {vals[0]*1000:.1f} mm | {math.degrees(vals[1]):.1f}° / {math.degrees(vals[2]):.1f}°")
            self.joint_display.setText("\n".join(lines))


        self.board_view.interactive = ((self.mode.currentText() == "Manual Test" and not self.busy and not self.fault)
                                       or self.submit.isEnabled())
        if rclpy.ok():
            rclpy.spin_once(
                self.node, timeout_sec=0.0
            , executor=executor_for(self.node))

        if self.cancelled:
            if self.worker.active:
                self.cancel_pub.publish(
                    String(data="CANCEL")
                )


    def closeEvent(self, event):

        if self.worker.active:

            self.stop()
            event.ignore()
            return

        self.running = False
        self.cancelled = True

        self.worker.shutdown()

        if not self.worker.wait(3000):
            self.log("Motion worker is still shutting down")
            event.ignore()
            return

        self.game.close()
        event.accept()



def main() -> int:
    """Keep the established desktop module entry point available."""
    from .desktop_application import main as run_desktop

    return run_desktop()


if __name__ == "__main__":
    sys.exit(main())
