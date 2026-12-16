from .ros_executor import executor_for
import os
import sys
import math
import json
import time
import tempfile

import rclpy

from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from PyQt5 import QtCore, QtGui, QtWidgets

from .chess_game_core import ChessGame, MotionStep
from .legacy_board import ChessBoard
from .legacy_scenarios import SCENARIOS
from .motion_worker import MotionWorker
from .interactive_gui import BoardNode
from chess_brain_handover.core import chess


PIECES = {
    "K": "♔", "Q": "♕", "R": "♖",
    "B": "♗", "N": "♘", "P": "♙",
    "k": "♚", "q": "♛", "r": "♜",
    "b": "♝", "n": "♞", "p": "♟"
}


class Window(QtWidgets.QWidget):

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

        self.setWindowTitle("Dual SCARA | Chess Arena")
        self.resize(1150, 760)

        self.cancel_pub = node.create_publisher(
            String, "/planar/cancel_execution", 10
        )

        self.joint_sub = node.create_subscription(
            JointState, "/joint_states",
            self.on_joints, 10
        )

        self.worker = MotionWorker(self)
        self.worker.completed.connect(self.worker_finished)
        self.worker.failed.connect(self.worker_failed)
        self.worker.message.connect(self.log)

        self.ros_timer = QtCore.QTimer(self)
        self.ros_timer.timeout.connect(self.tick)
        self.ros_timer.start(30)

        self.build_ui()
        self.refresh()
        self.worker.start()


    def build_ui(self):
        self.setWindowTitle("Dual SCARA • Local robot console")
        self.resize(1260, 840)
        root = QtWidgets.QVBoxLayout(self)
        heading = QtWidgets.QLabel("DUAL SCARA  /  CHESS ROBOT")
        heading.setObjectName("heading")
        root.addWidget(heading)
        self.status = QtWidgets.QLabel("Stopped • select a mode and press Start")
        self.status.setObjectName("status")
        self.status.setWordWrap(True)
        root.addWidget(self.status)
        split = QtWidgets.QSplitter()
        root.addWidget(split, 1)

        left = QtWidgets.QWidget()
        ll = QtWidgets.QVBoxLayout(left)
        def field(label, widget):
            ll.addWidget(QtWidgets.QLabel(label))
            ll.addWidget(widget)
        self.mode = QtWidgets.QComboBox()
        self.mode.addItems(["Human vs AI", "AI vs AI", "Manual Test"])
        self.execution = QtWidgets.QComboBox()
        self.execution.addItems(["Game Only", "Simulation", "Hardware"])
        field("LOCAL DESKTOP  •  ROS domain " + os.environ.get("ROS_DOMAIN_ID", "0"), self.mode)
        field("Execution backend", self.execution)
        self.description = QtWidgets.QLabel()
        self.description.setWordWrap(True)
        ll.addWidget(self.description)
        self.profile = QtWidgets.QLineEdit(os.environ.get("SCARA_GEOMETRY_FILE") or "workcell_bench_preview.yaml")
        self.profile.setReadOnly(True)
        field("Active geometry profile (launch configuration)", self.profile)
        self.human = QtWidgets.QComboBox()
        self.human.addItems(["White — robot1", "Black — robot2"])
        field("Human color / arm assignment", self.human)
        self.scenario = QtWidgets.QComboBox()
        self.scenario.addItems(list(SCENARIOS))
        field("Simulation test scenario", self.scenario)
        self.white_level = QtWidgets.QComboBox()
        self.black_level = QtWidgets.QComboBox()
        for box in (self.white_level, self.black_level):
            box.addItems(["easy", "medium", "strong", "max"])
        field("White engine", self.white_level)
        field("Black engine", self.black_level)
        self.ik_mode = QtWidgets.QComboBox()
        self.ik_mode.addItems(["Raw IK", "Calibrated IK"])
        self.ik_mode.setCurrentText("Calibrated IK")
        field("IK solver", self.ik_mode)
        self.motion_mode = QtWidgets.QComboBox()
        self.motion_mode.addItems(["Strict Final Angle", "Allow Waypoints"])
        self.motion_mode.setCurrentText("Allow Waypoints")
        field("Motion planning", self.motion_mode)
        row = QtWidgets.QHBoxLayout()
        self.start_button = QtWidgets.QPushButton("Start mode")
        self.start_button.setObjectName("start_mode")
        self.stop_button = QtWidgets.QPushButton("Stop mode")
        self.restart_button = QtWidgets.QPushButton("Restart / New Game")
        self.start_button.clicked.connect(self.start)
        self.stop_button.clicked.connect(self.stop)
        self.restart_button.clicked.connect(self.restart_game)
        row.addWidget(self.start_button)
        row.addWidget(self.stop_button)
        row.addWidget(self.restart_button)
        ll.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        self.pause_button = QtWidgets.QPushButton("Pause")
        self.resume_button = QtWidgets.QPushButton("Resume")
        self.pause_button.clicked.connect(self.pause)
        self.resume_button.clicked.connect(self.resume)
        row.addWidget(self.pause_button); row.addWidget(self.resume_button); ll.addLayout(row)
        self.pending_label = QtWidgets.QLabel("No pending move")
        self.pending_label.setWordWrap(True)
        ll.addWidget(self.pending_label)
        self.bin_label = QtWidgets.QLabel("Capture bins: empty")
        self.bin_label.setWordWrap(True)
        ll.addWidget(self.bin_label)
        self.effective = QtWidgets.QPlainTextEdit()
        self.effective.setReadOnly(True)
        self.effective.setMaximumHeight(140)
        if hasattr(self.node, "g"):
            g = self.node.g
            self.effective.setPlainText(
                "Board: " + str(g.raw["board"]["length"]) + " m\n"
                + "\n".join(f"{a}: {g.raw['capture_bins'][a]['slots']} simulation bin slots" for a in ("robot1","robot2"))
            )
        ll.addWidget(QtWidgets.QLabel("Effective ROS geometry"))
        ll.addWidget(self.effective)
        ll.addStretch(1)
        sidebar = QtWidgets.QScrollArea()
        sidebar.setWidgetResizable(True); sidebar.setWidget(left)
        sidebar.setMinimumWidth(270); sidebar.setMaximumWidth(360)
        split.addWidget(sidebar)

        centre = QtWidgets.QWidget()
        cl = QtWidgets.QVBoxLayout(centre)
        self.turn = QtWidgets.QLabel("Confirmed board • ready")
        self.turn.setObjectName("turn")
        cl.addWidget(self.turn)
        self.black_status = QtWidgets.QLabel("ROBOT 2 — BLACK")
        cl.addWidget(self.black_status)
        self.board_view = ChessBoard()
        self.board_view.square_clicked.connect(self.click_square)
        cl.addWidget(self.board_view, 1)
        self.white_status = QtWidgets.QLabel("ROBOT 1 — WHITE")
        cl.addWidget(self.white_status)
        row = QtWidgets.QHBoxLayout()
        self.uci = QtWidgets.QLineEdit()
        self.uci.setPlaceholderText("UCI move, e.g. e2e4")
        self.uci.setObjectName("uci_input")
        self.promotion = QtWidgets.QComboBox()
        for label,key in [("Queen","q"),("Rook","r"),("Bishop","b"),("Knight","n")]:
            self.promotion.addItem(label,key)
        self.submit = QtWidgets.QPushButton("Submit move")
        self.submit.setObjectName("submit_move")
        self.submit.clicked.connect(self.submit_uci)
        self.uci.returnPressed.connect(self.submit_uci)
        row.addWidget(self.uci,1); row.addWidget(self.promotion); row.addWidget(self.submit)
        cl.addLayout(row)
        self.flip = QtWidgets.QCheckBox("Flip board")
        self.flip.toggled.connect(lambda *_: self.refresh())
        cl.addWidget(self.flip)
        self.plan_result = QtWidgets.QLabel("Planning: —")
        self.execution_result = QtWidgets.QLabel("Execution / confirmation: —")
        for label in (self.plan_result, self.execution_result):
            label.setWordWrap(True); cl.addWidget(label)
        split.addWidget(centre)

        right = QtWidgets.QWidget()
        rl = QtWidgets.QVBoxLayout(right)
        right.setMaximumWidth(360)
        self.tabs = QtWidgets.QTabWidget()
        rl.addWidget(self.tabs)
        tests = QtWidgets.QWidget()
        tl = QtWidgets.QVBoxLayout(tests)
        self.manual_panel = QtWidgets.QGroupBox("Manual robot test")
        manual = QtWidgets.QVBoxLayout(self.manual_panel)
        self.test_arm = QtWidgets.QComboBox()
        self.test_arm.addItems(["robot1", "robot2"])
        self.test_square = QtWidgets.QComboBox()
        self.test_square.addItems([f+r for f in "abcdefgh" for r in "12345678"])
        self.test_square.setCurrentText("e4")
        self.test_piece = QtWidgets.QComboBox()
        self.test_piece.addItems(["Hover only", "pawn", "knight", "bishop", "rook", "queen", "king"])
        for label,widget in (("Arm for tests",self.test_arm),("Square",self.test_square),("Piece",self.test_piece)):
            manual.addWidget(QtWidgets.QLabel(label)); manual.addWidget(widget)
        self.test_z = QtWidgets.QCheckBox("Enable piece Z cycle")
        self.test_gripper = QtWidgets.QCheckBox("Enable gripper")
        self.test_gripper.setEnabled(False)
        self.test_gripper.setToolTip("Current Arduino bridge rejects gripper commands")
        self.test_home = QtWidgets.QCheckBox("Return HOME after test")
        for widget in (self.test_z,self.test_gripper,self.test_home):
            manual.addWidget(widget)
        self.test_execute = QtWidgets.QPushButton("Execute selected square")
        self.test_return = QtWidgets.QPushButton("Home / park selected arm")
        self.test_plan = QtWidgets.QPushButton("Plan approach (no movement)")
        self.test_probe = QtWidgets.QPushButton("Empty-square probe + retreat")
        self.test_execute.clicked.connect(lambda: self.manual_move(False))
        self.test_return.clicked.connect(lambda: self.manual_move(True))
        self.test_plan.clicked.connect(self.manual_plan)
        self.test_probe.clicked.connect(self.manual_probe)
        for widget in (self.test_plan,self.test_execute,self.test_probe,self.test_return):
            manual.addWidget(widget)
        tl.addWidget(self.manual_panel)
        joints = QtWidgets.QGroupBox("Live model joints")
        jl = QtWidgets.QVBoxLayout(joints)
        self.joint_display = QtWidgets.QLabel("Waiting for joint states")
        jl.addWidget(self.joint_display)
        self.joint_targets = []
        for label, limits, default in (("J2 target (deg)",(-145,145),90),("J3 target (deg)",(-155,155),0)):
            spin = QtWidgets.QDoubleSpinBox()
            spin.setRange(*limits); spin.setDecimals(3); spin.setValue(default)
            slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            slider.setRange(limits[0]*100,limits[1]*100)
            slider.setValue(default*100)
            slider.valueChanged.connect(lambda value, box=spin: box.setValue(value/100))
            def update_slider(value, control=slider):
                control.blockSignals(True); control.setValue(round(value*100)); control.blockSignals(False)
            spin.valueChanged.connect(update_slider)
            jl.addWidget(QtWidgets.QLabel(label)); jl.addWidget(slider); jl.addWidget(spin)
            self.joint_targets.append(spin)
        self.joint_plan = QtWidgets.QPushButton("Plan joint target")
        self.joint_run = QtWidgets.QPushButton("Execute joint target (simulation)")
        self.joint_plan.clicked.connect(lambda: self.manual_plan(joints=True))
        self.joint_run.clicked.connect(lambda: self.manual_plan(joints=True, execute=True))
        jl.addWidget(self.joint_plan); jl.addWidget(self.joint_run)
        tl.addWidget(joints)
        self.operator = QtWidgets.QPushButton("Confirm simulated promotion")
        self.operator.setEnabled(False)
        self.operator.clicked.connect(self.confirm_promotion)
        tl.addWidget(self.operator)
        self.state_button = QtWidgets.QPushButton("Refresh state")
        self.state_button.clicked.connect(self.refresh)
        tl.addWidget(self.state_button)
        tl.addStretch(1)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True); scroll.setWidget(tests)
        self.tabs.addTab(scroll,"Controls")
        self.history = QtWidgets.QListWidget()
        self.tabs.addTab(self.history,"Confirmed moves")
        self.logs = QtWidgets.QPlainTextEdit()
        self.logs.setReadOnly(True); self.logs.setMaximumBlockCount(2000)
        self.tabs.addTab(self.logs,"Logs / errors")
        split.addWidget(right); split.setSizes([300,600,320])
        footer = QtWidgets.QHBoxLayout()
        note = QtWidgets.QLabel("Simulation capture uses configured bins. Physical capture requires a working gripper.")
        note.setWordWrap(True)
        footer.addWidget(note,1)
        stop = QtWidgets.QPushButton("■ Software motion stop")
        stop.setObjectName("motion_stop")
        stop.clicked.connect(self.stop)
        footer.addWidget(stop); root.addLayout(footer)
        self.mode.currentIndexChanged.connect(self.change_mode)
        self.execution.currentIndexChanged.connect(self.change_mode)
        self.human.currentIndexChanged.connect(lambda *_: self.refresh())
        self.setStyleSheet('''QWidget { background:#14202d;color:#e1e9ef;font-size:13px; }
        QMainWindow {background:#14202d;} QLabel#heading {font-size:20px;font-weight:700;padding:8px;}
        QLabel#status {background:#203547;padding:10px;border-radius:6px;}
        QLabel#turn {font-size:16px;font-weight:600;}
        QPushButton {background:#294353;border:1px solid #4c6776;border-radius:5px;padding:8px;}
        QPushButton:hover {background:#365b6b;} QPushButton:disabled {color:#71808d;background:#1b2b38;}
        QPushButton#start_mode,QPushButton#submit_move {background:#24786d;} QPushButton#motion_stop {background:#943e40;}
        QLineEdit,QComboBox,QPlainTextEdit,QListWidget,QDoubleSpinBox {background:#1d3040;border:1px solid #425a69;border-radius:4px;padding:5px;}
        QGroupBox {border:1px solid #425a69;border-radius:4px;margin-top:9px;padding-top:12px;}
        QTabBar::tab {padding:8px;background:#203547;} QTabBar::tab:selected {background:#365b6b;}
        ''')
        self.change_mode()

    def submit_uci(self):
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

    def manual_plan(self, joints=False, execute=False):
        if self.running or self.busy or self.fault or self.mode.currentText() != "Manual Test":
            return
        if self.execution.currentText() != "Simulation":
            self.log("Planning / joint target tests require Simulation")
            return
        self.manual_active = True
        self.running = self.busy = True
        self.cancelled = False
        self.execution_mode = "Simulation"
        self.arm = self.test_arm.currentText()
        self.sequence = []
        self.current_step = MotionStep("joints" if joints else self.test_square.currentText())
        value = self.test_piece.currentText()
        piece = value if value != "Hover only" and not joints else None
        self.plan_result.setText("Planning: checking MoveIt route")
        try:
            self.worker.submit(self.arm, "joints" if joints else self.test_square.currentText(),
                               "Simulation", piece,
                               ik_mode="CALIBRATED" if self.ik_mode.currentIndex() else "RAW",
                               strict=self.motion_mode.currentIndex() == 0,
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

            if not info["home"] or not info["enabled"]:
                raise RuntimeError(
                    f"{arm}: not initialized"
                )

            if max(abs(x) for x in info["position"]) > 1:
                raise RuntimeError(
                    f"{arm}: not at logical HOME"
                )


    def initialize_hardware(self):

        states = {}

        for arm in ("robot1", "robot2"):

            states[arm] = json.loads(
                self.service(arm, "motion_status")
            )

            if not states[arm]["serial"]:
                raise RuntimeError(
                    f"{arm}: serial disconnected"
                )

            if max(abs(x) for x in states[arm]["position"]) > 1:
                raise RuntimeError(
                    f"{arm}: not at logical HOME"
                )

            if states[arm]["enabled"] and not states[arm]["home"]:
                raise RuntimeError(
                    f"{arm}: inconsistent bridge state"
                )

        if not all(s["home"] for s in states.values()):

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


    def start(self):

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
                if not self.initialize_hardware():
                    self.log("Start cancelled")
                    return

            mode = (
                "human_vs_ai"
                if self.mode.currentIndex() == 0
                else "ai_vs_ai"
            )

            self.game.start(
                mode,
                self.white_level.currentText(),
                self.black_level.currentText(),
                human_color=chess.WHITE if self.human.currentIndex() == 0 else chess.BLACK,
                fen=SCENARIOS[self.scenario.currentText()]
            )

            self.running = True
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
            QtCore.QTimer.singleShot(300, self.next_turn)


    def refresh(self):
        manual = self.mode.currentText() == "Manual Test"
        human_ready = self.running and not self.paused and not self.busy and not self.fault and self.game.human_turn()
        self.board_view.interactive = (manual and not self.busy and not self.fault) or human_ready
        fen = "8/8/8/8/8/8/8/8" if manual else self.game.board.fen()
        self.board_view.set_position(fen, self.manual_target if manual else self.selected,
                                     self.flip.isChecked(), self.last_move)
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

        if self.running or self.busy or self.fault:
            self.log("Cannot execute: busy or fault latched")
            return

        mode = self.execution.currentText()

        if mode not in ("Simulation", "Hardware"):
            self.log("Select Simulation or Hardware")
            return

        self.execution_mode = mode

        if mode == "Hardware":

            self.ik_mode.setCurrentText("Calibrated IK")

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

        if not home and self.test_home.isChecked():
            self.sequence.append("home")

        self.mode.setEnabled(False)
        self.execution.setEnabled(False)

        self.run_step()

    def click_square(self, square):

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

        if self.game.board.is_game_over(claim_draw=True):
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

        self.prepare_move()


    def prepare_move(self, uci=None):

        if self.busy or not self.running:
            return

        self.busy = True

        try:

            plan = self.game.prepare(uci)
            self.arm = self.game.robot()
            self.sequence = self.game.motion_sequence()
            if self.execution_mode == "Hardware" and (plan.captured or plan.promotion):
                raise RuntimeError("Automatic capture/promotion requires physical gripper support. Current bridge disables gripper commands. No motion dispatched.")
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
                QtCore.QTimer.singleShot(250, self.commit)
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

        ik_mode = (
            "RAW"
            if self.ik_mode.currentIndex() == 0
            else "CALIBRATED"
        )

        strict = (
            self.motion_mode.currentIndex() == 0
        )

        if self.execution_mode == "Hardware":
            ik_mode = "CALIBRATED"

        self.logs.appendPlainText(
            f"IK={ik_mode} | STRICT={strict}"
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



    def restart_game(self):
        if self.restarting:
            return

        if self.busy or self.worker.active:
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
        if QtWidgets.QMessageBox.question(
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

        if self.restarting:
            if not result.get('executed', False):
                self.restart_failed('HOME execution not confirmed')
                return
            if self.execution_mode == 'Hardware' and not result.get('hardware_done', False):
                self.restart_failed('Hardware HOME DONE not confirmed')
                return
            QtCore.QTimer.singleShot(150, self.restart_next_arm)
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
            if step.operation == "drop":
                self.log(f"SIMULATED RELEASE: {step.piece} into {step.target}")
                slot = int(step.target.split(":")[1])
                self.node.capture_markers[(self.arm, slot)] = step.piece

        if result.get("actual_final_rad"):
            self.logs.appendPlainText(
                "Final joints: " +
                str(result["actual_final_rad"])
            )

        QtCore.QTimer.singleShot(
            150, self.run_step
        )


    def worker_failed(self, reason):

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

            QtCore.QTimer.singleShot(400, self.next_turn)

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

        if self.restarting:
            self.log('Restart in progress; use the software motion stop for emergencies')
            return

        if self.busy and self.execution_mode != "Game Only":

            self.fail("Operator requested STOP")

        else:

            self.cancelled = True
            self.end_game()
            self.log("GAME STOPPED")


    def tick(self):

        self.restart_button.setEnabled(
            not self.restarting and not self.busy and not self.worker.active
            and not self.fault
        )

        configurable = not self.running and not self.busy
        self.ik_mode.setEnabled(configurable)
        self.motion_mode.setEnabled(configurable)
        for widget in (self.mode, self.execution, self.human, self.scenario, self.white_level,
                       self.black_level, self.test_execute, self.test_return, self.test_plan,
                       self.test_probe, self.joint_plan, self.joint_run, self.start_button):
            widget.setEnabled(configurable and not self.fault)
        self.scenario.setEnabled(configurable and self.execution.currentText() != "Hardware")
        manual = configurable and self.mode.currentText() == "Manual Test" and not self.fault
        self.manual_panel.setEnabled(manual)
        self.joint_plan.setEnabled(manual and self.execution.currentText() == "Simulation")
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



def main():

    rclpy.init()

    node = BoardNode()

    app = QtWidgets.QApplication(sys.argv)

    window = Window(node)
    window.show()

    try:
        return app.exec_()
    finally:
        window.ros_timer.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
