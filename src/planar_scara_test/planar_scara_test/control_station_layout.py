"""Operator panel layout and Qt signal wiring."""

import os

from PyQt5 import QtCore, QtWidgets

from .chessboard_widget import ChessBoard
from .control_station_theme import CONTROL_STATION_STYLE
from .legacy_scenarios import SCENARIOS


def build_control_station(self) -> None:
    """Assemble the control panels and connect operator events."""
    self.setWindowTitle("Dual SCARA Robotic Chess System")
    self.resize(1260, 840)
    root = QtWidgets.QVBoxLayout(self)
    heading = QtWidgets.QLabel("Dual SCARA Robotic Chess System")
    heading.setObjectName("heading")
    root.addWidget(heading)
    self.status = QtWidgets.QLabel("Stopped • select a mode and press Start")
    self.status.setObjectName("status")
    self.status.setWordWrap(True)
    root.addWidget(self.status)
    split = QtWidgets.QSplitter()
    root.addWidget(split, 1)

    split.addWidget(_game_settings(self))
    split.addWidget(_chessboard_panel(self))
    split.addWidget(_robot_controls(self))
    split.setSizes([300, 600, 320])

    footer = QtWidgets.QHBoxLayout()
    note = QtWidgets.QLabel(
        "Simulation capture uses configured bins. Physical capture requires a working gripper."
    )
    note.setWordWrap(True)
    footer.addWidget(note, 1)
    stop = QtWidgets.QPushButton("■ Software motion stop")
    stop.setObjectName("motion_stop")
    stop.clicked.connect(self.stop)
    footer.addWidget(stop)
    root.addLayout(footer)
    self.mode.currentIndexChanged.connect(self.change_mode)
    self.execution.currentIndexChanged.connect(self.change_mode)
    self.human.currentIndexChanged.connect(lambda *_: self.refresh())
    self.setStyleSheet(CONTROL_STATION_STYLE)
    self.change_mode()


def _game_settings(self) -> QtWidgets.QWidget:
    """Create mode, engine and motion planning controls."""
    left = QtWidgets.QWidget()
    ll = QtWidgets.QVBoxLayout(left)

    def field(label, widget):
        ll.addWidget(QtWidgets.QLabel(label))
        ll.addWidget(widget)

    self.mode = QtWidgets.QComboBox()
    self.mode.addItems(
        ["Human vs AI", "AI vs AI", "Manual Test", "Human vs Human"])
    self.execution = QtWidgets.QComboBox()
    self.execution.addItems(["Game Only", "Simulation", "Hardware"])
    field(
        "LOCAL DESKTOP  •  ROS domain " + os.environ.get("ROS_DOMAIN_ID", "0"),
        self.mode)
    field("Execution backend", self.execution)
    self.description = QtWidgets.QLabel()
    self.description.setWordWrap(True)
    ll.addWidget(self.description)
    self.profile = QtWidgets.QLineEdit(
        os.environ.get("SCARA_GEOMETRY_FILE") or "workcell_bench_preview.yaml")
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
    self.ik_modes = {}

    for arm in ("robot1", "robot2"):
        combo = QtWidgets.QComboBox()
        combo.addItems(["Raw IK", "Calibrated IK"])
        combo.setCurrentText("Calibrated IK")
        self.ik_modes[arm] = combo
        field(f"{arm.upper()} IK solver", combo)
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
    row.addWidget(self.pause_button)
    row.addWidget(self.resume_button)
    ll.addLayout(row)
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
            "Board: " + str(g.raw["board"]["length"]) + " m\n" + "\n".join(
                f"{a}: {g.raw['capture_bins'][a]['slots']} simulation bin slots"
                for a in ("robot1", "robot2")))
    ll.addWidget(QtWidgets.QLabel("Effective ROS geometry"))
    ll.addWidget(self.effective)
    ll.addStretch(1)
    sidebar = QtWidgets.QScrollArea()
    sidebar.setWidgetResizable(True)
    sidebar.setWidget(left)
    sidebar.setMinimumWidth(270)
    sidebar.setMaximumWidth(360)

    return sidebar


def _chessboard_panel(self) -> QtWidgets.QWidget:
    """Create the board and confirmed move controls."""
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
    for label, key in [("Queen", "q"), ("Rook", "r"), ("Bishop", "b"),
                       ("Knight", "n")]:
        self.promotion.addItem(label, key)
    self.submit = QtWidgets.QPushButton("Submit move")
    self.submit.setObjectName("submit_move")
    self.submit.clicked.connect(self.submit_uci)
    self.uci.returnPressed.connect(self.submit_uci)
    row.addWidget(self.uci, 1)
    row.addWidget(self.promotion)
    row.addWidget(self.submit)
    cl.addLayout(row)
    self.flip = QtWidgets.QCheckBox("Flip board")
    self.flip.toggled.connect(lambda *_: self.refresh())
    cl.addWidget(self.flip)
    self.plan_result = QtWidgets.QLabel("Planning: —")
    self.execution_result = QtWidgets.QLabel("Execution / confirmation: —")
    for label in (self.plan_result, self.execution_result):
        label.setWordWrap(True)
        cl.addWidget(label)

    return centre


def _robot_controls(self) -> QtWidgets.QWidget:
    """Create manual controls, confirmed history and log tabs."""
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
    self.test_square.addItems([f + r for f in "abcdefgh" for r in "12345678"])
    self.test_square.setCurrentText("e4")
    self.test_piece = QtWidgets.QComboBox()
    self.test_piece.addItems(
        ["Hover only", "pawn", "knight", "bishop", "rook", "queen", "king"])
    for label, widget in (("Arm for tests", self.test_arm),
                          ("Square", self.test_square), ("Piece",
                                                         self.test_piece)):
        manual.addWidget(QtWidgets.QLabel(label))
        manual.addWidget(widget)
    self.test_z = QtWidgets.QCheckBox("Enable piece Z cycle")
    self.test_gripper = QtWidgets.QCheckBox("Enable gripper")
    self.test_gripper.setEnabled(False)
    self.test_gripper.setToolTip("Enable Z cycle before using gripper")
    self.test_z.toggled.connect(self.test_gripper.setEnabled)
    self.test_z.toggled.connect(lambda enabled: self.test_gripper.setChecked(
        False) if not enabled else None)
    self.test_home = QtWidgets.QCheckBox("Return HOME after test")
    for widget in (self.test_z, self.test_gripper, self.test_home):
        manual.addWidget(widget)
    self.test_execute = QtWidgets.QPushButton("Execute selected square")
    self.test_return = QtWidgets.QPushButton("Home / park selected arm")
    self.test_plan = QtWidgets.QPushButton("Plan approach (no movement)")
    self.test_probe = QtWidgets.QPushButton("Empty-square probe + retreat")
    self.test_execute.clicked.connect(lambda: self.manual_move(False))
    self.test_return.clicked.connect(lambda: self.manual_move(True))
    self.test_plan.clicked.connect(self.manual_plan)
    self.test_probe.clicked.connect(self.manual_probe)
    for widget in (self.test_plan, self.test_execute, self.test_probe,
                   self.test_return):
        manual.addWidget(widget)
    tl.addWidget(self.manual_panel)
    joints = QtWidgets.QGroupBox("Live model joints")
    jl = QtWidgets.QVBoxLayout(joints)
    self.joint_display = QtWidgets.QLabel("Waiting for joint states")
    jl.addWidget(self.joint_display)
    self.joint_targets = []
    for label, limits, default in (("J2 target (deg)", (-145, 145), 90),
                                   ("J3 target (deg)", (-155, 155), 0)):
        spin = QtWidgets.QDoubleSpinBox()
        spin.setRange(*limits)
        spin.setDecimals(3)
        spin.setValue(default)
        slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        slider.setRange(limits[0] * 100, limits[1] * 100)
        slider.setValue(default * 100)
        slider.valueChanged.connect(
            lambda value, box=spin: box.setValue(value / 100))

        def update_slider(value, control=slider):
            control.blockSignals(True)
            control.setValue(round(value * 100))
            control.blockSignals(False)

        spin.valueChanged.connect(update_slider)
        jl.addWidget(QtWidgets.QLabel(label))
        jl.addWidget(slider)
        jl.addWidget(spin)
        self.joint_targets.append(spin)
    self.joint_plan = QtWidgets.QPushButton("Plan joint target")
    self.joint_run = QtWidgets.QPushButton("Execute joint target (simulation)")
    self.joint_plan.clicked.connect(lambda: self.manual_plan(joints=True))
    self.joint_run.clicked.connect(
        lambda: self.manual_plan(joints=True, execute=True))
    jl.addWidget(self.joint_plan)
    jl.addWidget(self.joint_run)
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
    scroll.setWidgetResizable(True)
    scroll.setWidget(tests)
    self.tabs.addTab(scroll, "Controls")
    self.history = QtWidgets.QListWidget()
    self.tabs.addTab(self.history, "Confirmed moves")
    self.logs = QtWidgets.QPlainTextEdit()
    self.logs.setReadOnly(True)
    self.logs.setMaximumBlockCount(2000)
    self.tabs.addTab(self.logs, "Logs / errors")
    return right
