"""Tablet game commands using the existing desktop GUI."""

import time
import os
import chess
from .tablet_manual_commands import TabletManualCommands



def normalize_tablet_roles(roles):

    if not isinstance(roles, (list, tuple)) or len(roles) != 2:
        raise RuntimeError("Exactly two player roles required")

    mapping = {
        "human": "You",
        "you": "You",
        "ai": "AI"
    }

    result = []

    for role in roles:

        key = str(role).lower()

        if key not in mapping:
            raise RuntimeError("Invalid player role")

        result.append(mapping[key])

    return result


class TabletGameCommands:

    def __init__(self, adapter):

        self.adapter = adapter
        self.window = adapter.window

        self.request = None
        self.owner = None
        self.roles = None
        self.processing = False

        self.last_sid = None
        self.last_id = 0
        self.manual = TabletManualCommands(self)

    def reply(self, d, kind, **fields):

        self.adapter.publish(
            self.adapter.reply_pub,
            dict(
                v=2,
                sid=d["sid"],
                type=kind,
                id=d["id"],
                **fields
            )
        )

    def queue(self, data):

        sid = data["sid"]
        rid = data["id"]

        if sid != self.last_sid:

            self.manual.plan = None

            self.last_sid = sid
            self.last_id = 0

        if rid <= self.last_id:
            return

        self.last_id = rid

        if self.request is not None:

            if self.request["op"] == "stop":
                self.reply(
                    data,
                    "error",
                    reason="STOP verification already in progress"
                )
                return

            if data["op"] != "stop":

                self.reply(
                    data,
                    "error",
                    reason="Another command is active"
                )
                return

            self.reply(
                self.request,
                "error",
                reason="Superseded by STOP"
            )

        self.request = dict(data)

        self.request["_phase"] = "queued"

        self.reply(data, "ack")

    def finish(self, d, **fields):

        if self.request is not d:
            return

        self.request = None

        self.reply(d, "done", **fields)

    def reject(self, d, reason):

        if self.request is not d:
            return

        self.request = None

        self.reply(
            d,
            "error",
            reason=str(reason)
        )

    def tick(self):

        if self.processing:
            return

        self.processing = True

        try:

            self.process()

        finally:

            self.processing = False

    def process(self):

        a = self.adapter
        w = self.window
        d = self.request

        connected = (
            a.sid is not None
            and time.monotonic() - a.last_link < 3.5
        )

        if d is not None and d["op"] == "stop":
            try:
                self.execute(d)
            except Exception as exc:
                self.reject(d, exc)

            return

        # Ownership survives natural game over until explicit End/STOP.
        # Otherwise an AI match cannot close its owned ROS session.

        if not connected or (
            self.owner is not None
            and self.owner != a.sid
        ):

            if self.owner and w.running and not w.paused:

                w.pause()

                w.log(
                    "TABLET LINK LOST: "
                    "Game paused; no automatic replay"
                )

            if d is not None and (d["op"] == "stop" or (d["op"] == "sync" and self.owner and w.paused)):

                if connected and d["sid"] == a.sid:

                    try:
                        self.execute(d)
                    except Exception as exc:
                        self.reject(d, exc)

                    return

            if d is not None and connected:

                self.reject(
                    d,
                    "Previous game session requires recovery"
                )

            else:
                self.request = None

            return

        if d is None:
            return

        if d["sid"] != a.sid:

            self.request = None
            return

        try:

            self.execute(d)

        except Exception as exc:

            self.reject(d, exc)

    def execute(self, d):

        w = self.window
        op = d["op"]

        if op in self.manual.OPS:
            self.manual.execute(d)
            return

        if op in ("stop", "start", "restart"):
            self.manual.plan = None

        if d["_phase"] == "restarting":

            if w.fault or w.cancelled:

                raise RuntimeError(
                    "HOME recovery blocked"
                )

            if w.restarting or w.busy or w.worker.active:
                return

            if w.running:

                raise RuntimeError(
                    "Restart did not finish"
                )

            if w.game.board.fen() != chess.STARTING_FEN:

                raise RuntimeError(
                    "Board reset not verified"
                )

            if not w.at_home():

                raise RuntimeError(
                    "Both arms HOME not verified"
                )

            if w.execution.currentText() == "Hardware":
                w.check_hardware_home()

                for name in ("robot1", "robot2"):
                    state = w.service(
                        name, "gripper_status"
                    ).strip().upper()

                    if state != "OPEN":
                        raise RuntimeError(
                            f"{name}: final gripper state unverified"
                        )

            self.owner = None

            self.finish(
                d,
                fen=w.game.board.fen(),
                verified=True
            )

            return

        if d["_phase"] == "motion":

            if w.fault or w.cancelled:

                raise RuntimeError("Motion blocked")

            if w.busy or w.worker.active:
                if time.monotonic() - d.get("_last_progress", 0) >= 15:
                    self.reply(d, "progress", stage=("Confirm simulated promotion on laptop" if w.promotion_pending else "Motion in progress"))
                    d["_last_progress"] = time.monotonic()
                return

            board = w.game.board

            if len(board.move_stack) != d["_ply"] + 1:

                raise RuntimeError(
                    "Move completion not verified"
                )

            uci = board.peek().uci()

            if op == "move" and uci != d["uci"]:

                raise RuntimeError(
                    "Unexpected completed move"
                )

            expected = chess.Board(d["fen"])
            move = chess.Move.from_uci(uci)

            if move not in expected.legal_moves:

                raise RuntimeError("Illegal completed move")

            expected.push(move)

            if expected.fen() != board.fen():

                raise RuntimeError("Post-move FEN mismatch")

            self.finish(
                d,
                uci=uci,
                fen=board.fen(),
                verified=True
            )
            return

        if d["_phase"] == "stopping":

            if w.worker.active or w.busy:
                return

            if w.running or w.fault:

                raise RuntimeError("STOP not confirmed or motion fault latched")

            self.owner = None

            self.finish(d)
            return

        if op == "stop" and w.execution.currentText() == "Hardware":
            from std_msgs.msg import String
            from std_srvs.srv import Trigger

            if d["_phase"] != "hardware_stopping":
                w.motion_generation += 1
                w.running = False
                w.cancelled = True
                w.fault = True
                w.paused = True
                w.restarting = False
                w.restart_arms = []
                w.sequence = []
                w.busy = True

                w.cancel_pub.publish(String(data="CANCEL"))

                requests = []

                for arm in ("robot1", "robot2"):
                    client = w.node.create_client(
                        Trigger, f"/{arm}/arduino/stop"
                    )

                    try:
                        future = client.call_async(Trigger.Request())
                    except Exception:
                        future = None

                    requests.append((arm, client, future))

                d["_hardware_stop"] = requests
                d["_stop_deadline"] = time.monotonic() + 15.0
                d["_phase"] = "hardware_stopping"

                w.log("HARDWARE STOP REQUESTED")
                return

            requests = d["_hardware_stop"]

            complete = all(
                future is None or future.done()
                for arm, client, future in requests
            )

            expired = time.monotonic() >= d["_stop_deadline"]

            if not expired and (
                not complete or w.worker.active or w.active_goals
            ):
                return

            errors = []

            for arm, client, future in requests:
                try:
                    if future is None or not future.done():
                        raise RuntimeError("STOP response unavailable")

                    response = future.result()

                    if response is None or not response.success:
                        raise RuntimeError("STOP rejected")

                    w.log(f"{arm}: STOP ACK")
                except Exception as exc:
                    errors.append(f"{arm}: {exc}")
                finally:
                    w.node.destroy_client(client)

            d.pop("_hardware_stop", None)

            if w.worker.active or w.active_goals:
                errors.append("MoveIt cancellation not verified")

            w.busy = bool(w.worker.active or w.active_goals)
            self.owner = None

            if errors:
                raise RuntimeError("; ".join(errors))

            w.log("HARDWARE STOP ACKNOWLEDGED - REINITIALIZATION REQUIRED")
            self.finish(d)
            return

        if op == "stop":

            if w.execution.currentText() != "Simulation":

                raise RuntimeError("Unsupported STOP mode")

            w.stop()

            d["_phase"] = "stopping"
            return

        mode = w.execution.currentText()

        if mode not in ("Simulation", "Hardware"):
            raise RuntimeError("Unsupported game execution mode")

        if mode == "Hardware":

            if os.environ.get(
                "INNO_HARDWARE_COMMISSIONED", "0"
            ) != "1":
                raise RuntimeError(
                    "Hardware game commissioning required"
                )

            if op == "restart":
                from .tablet_hardware_guard import (
                    require_hardware_restart
                )

                if d.get("confirmed") is not True:
                    raise RuntimeError(
                        "Physical restart confirmation required"
                    )

                require_hardware_restart(
                    w, self.adapter.health
                )

                for name in ("robot1", "robot2"):
                    state = w.service(
                        name, "gripper_status"
                    ).strip().upper()

                    if state != "OPEN":
                        raise RuntimeError(
                            f"{name}: gripper OPEN not verified"
                        )

        if w.fault or w.restarting:

            raise RuntimeError("System requires recovery")

        if op == "restart":

            if (
                w.running or w.busy or w.worker.active
                or w.sim_stopping or w.active_goals
            ):

                raise RuntimeError(
                    "Stop the current game first"
                )

            if d.get("confirmed") is not True:

                raise RuntimeError(
                    "Restart confirmation required"
                )

            d["_phase"] = "restarting"

            w.restart_game(confirmed=True)

            if not w.restarting:

                raise RuntimeError(
                    "Desktop restart rejected"
                )

            return

        if op == "start":

            if w.cancelled:
                raise RuntimeError("Restart required")
            self.start(d)
            return

        if op == "sync":

            # BUG-025: Verify simulation recovery before ownership transfer.
            if mode == "Simulation" and self.owner != self.adapter.sid:
                if w.running and (not self.owner or not w.paused):
                    raise RuntimeError("Paused owned game required for recovery")

                if w.active_goals or w.sim_stopping:
                    raise RuntimeError("Motion recovery still in progress")

            if w.busy or w.worker.active:

                raise RuntimeError("Motion in progress")

            if d["fen"] != w.game.board.fen():

                raise RuntimeError("Board mismatch")

            if w.fault or w.cancelled or w.restarting or w.game.pending:
                raise RuntimeError("Game requires recovery")
            if not w.at_home():
                raise RuntimeError("Both arms HOME not verified")
            if mode == "Hardware":
                from .tablet_hardware_guard import (
                    require_hardware_ready
                )

                if w.running and self.owner != self.adapter.sid:
                    if not self.owner or not w.paused:
                        raise RuntimeError(
                            "Paused owned game required for recovery"
                        )

                require_hardware_ready(
                    w, self.adapter.health,
                    1, "cal",
                    allow_game=True
                )

            if self.owner and w.running and w.paused:
                self.owner = self.adapter.sid
            self.finish(d, fen=w.game.board.fen(), verified=True)
            return

        if self.owner != self.adapter.sid:

            raise RuntimeError("Tablet does not own game")

        if not w.running and op != "end":

            raise RuntimeError("Game not running")

        if op == "pause":

            w.pause()
            self.finish(d)
            return

        if w.busy or w.worker.active:

            raise RuntimeError("Motion in progress")

        if op == "resume":

            if d["fen"] != w.game.board.fen():

                raise RuntimeError("Board mismatch")

            if mode == "Hardware":
                from .tablet_hardware_guard import (
                    require_hardware_ready
                )

                require_hardware_ready(
                    w, self.adapter.health,
                    1, "cal",
                    allow_game=True
                )

            w.resume()

            self.finish(
                d,
                fen=w.game.board.fen(),
                verified=True
            )
            return

        if op == "end":
            # A normal turn is committed only at HOME. Do not schedule any
            # extra motion for End; verify idle/HOME before clearing the board.
            if w.active_goals or w.game.pending or w.restarting or w.cancelled:
                raise RuntimeError("Game not idle; STOP and recover first")
            if not w.at_home():
                raise RuntimeError("Both arms HOME not verified")
            if mode == "Hardware":
                w.check_hardware_home()
                for name in ("robot1", "robot2"):
                    if w.service(name, "gripper_status").strip().upper() != "OPEN":
                        raise RuntimeError(f"{name}: gripper OPEN not verified")
            w.motion_generation += 1
            w.finish_restart()
            if w.fault or w.running or w.game.board.fen() != chess.STARTING_FEN:
                raise RuntimeError("End board reset not verified")
            self.owner = None
            self.finish(d, fen=w.game.board.fen(), verified=True)
            return

        if op in ("move", "ai"):

            if mode == "Hardware":
                from .tablet_hardware_guard import (
                    require_hardware_ready
                )

                if w.paused:
                    raise RuntimeError("Game paused")

                require_hardware_ready(
                    w, self.adapter.health,
                    d.get("arm"), "cal",
                    allow_game=True
                )

            self.move(d)
            return

        raise RuntimeError("Unsupported game command")

    def start(self, d):

        w = self.window

        if w.running or w.busy or w.worker.active:

            raise RuntimeError("System busy")

        from .legacy_scenarios import SCENARIOS
        scenario = next((name for name, fen in SCENARIOS.items() if fen == d["fen"]), None)
        if scenario is None:
            raise RuntimeError("Unknown simulation test position")
        if w.execution.currentText() == "Hardware" and d["fen"] != chess.STARTING_FEN:
            raise RuntimeError("Standard initial position required in Hardware")

        roles = d["roles"]
        roles = normalize_tablet_roles(roles)
        roles = [
            {"human": "You", "ai": "AI"}.get(str(r).lower(), r)
            for r in roles
        ]

        if roles == ["You", "You"]:

            mode = "Human vs Human"

        elif roles == ["AI", "AI"]:

            mode = "AI vs AI"

        elif roles in (["You", "AI"], ["AI", "You"]):

            mode = "Human vs AI"

            w.human.setCurrentIndex(
                0 if roles[0] == "You" else 1
            )

        else:

            raise RuntimeError("Invalid player roles")

        w.mode.setCurrentText(mode)

        if w.mode.currentText() != mode:

            raise RuntimeError("Game mode unavailable")

        requested = d.get("levels") or [
            d.get("level", "medium"),
            d.get("level", "medium")
        ]

        if not isinstance(requested, (list, tuple)):
            raise RuntimeError("Invalid AI levels")

        if len(requested) != 2:
            raise RuntimeError("Two AI levels required")

        controls = [w.white_level, w.black_level]

        for control, level in zip(controls, requested):

            level = str(level).lower()

            if level == "hard":
                level = "strong"

            available = {
                control.itemText(i).lower():
                control.itemText(i)
                for i in range(control.count())
            }

            if level not in available:
                raise RuntimeError(
                    "Unsupported AI level: " + level
                )

            control.setCurrentText(available[level])

        w.scenario.setCurrentText(scenario)
        if w.scenario.currentText() != scenario:
            raise RuntimeError("Scenario selection unavailable")

        if w.execution.currentText() == "Hardware":

            if d.get("confirmed") is not True:
                raise RuntimeError(
                    "Physical HOME confirmation required"
                )

            health = self.adapter.health.snapshot(w)

            for key in (
                "mega", "uno1", "uno2",
                "moveit", "controllers", "rviz"
            ):
                if health.get(key) != "ready":
                    raise RuntimeError(f"{key}: not ready")

            if not w.at_home():
                raise RuntimeError(
                    "Both arms must be at model HOME"
                )

            for name in ("robot1", "robot2"):

                state = health["arms"][name]
                hw = state.get("hardware") or {}

                if not state.get("feedback"):
                    raise RuntimeError(
                        f"{name}: stale feedback"
                    )

                if hw.get("serial") is not True:
                    raise RuntimeError(
                        f"{name}: disconnected"
                    )

                if hw.get("busy") is not False:
                    raise RuntimeError(
                        f"{name}: hardware busy"
                    )

            w.log(
                "HARDWARE START: awaiting verified HOME initialization"
            )

        self.owner = self.adapter.sid
        self.roles = list(d["roles"])

        try:

            if w.execution.currentText() == "Hardware":
                w.start(
                    hardware_confirmed=d.get("confirmed") is True
                )
            else:
                w.start()

            if not w.running or w.fault:

                raise RuntimeError("Desktop start rejected")

            if w.game.board.fen() != d["fen"]:

                w.stop()

                raise RuntimeError("Initial board mismatch")

        except Exception:

            self.owner = None
            raise

        self.finish(
            d,
            fen=w.game.board.fen(),
            verified=True
        )

    def move(self, d):

        w = self.window
        board = w.game.board

        if w.paused:

            raise RuntimeError("Game paused")

        if d["fen"] != board.fen():

            raise RuntimeError("Stale board")

        arm = 1 if board.turn == chess.WHITE else 2

        if d["arm"] != arm:

            raise RuntimeError("Wrong robot turn")

        human = w.game.human_turn()

        if (d["op"] == "move") != human:

            raise RuntimeError("Wrong player")

        uci = None

        if d["op"] == "move":

            uci = d["uci"]

            move = chess.Move.from_uci(uci)

            if move not in board.legal_moves:

                raise RuntimeError("Illegal move")

        d["_ply"] = len(board.move_stack)
        d["_phase"] = "motion"

        w.prepare_move(uci)
        if w.game.pending and not w.fault:
            self.reply(d, "progress", stage="Executing " + w.game.pending.uci.upper())
        d["_last_progress"] = time.monotonic()
