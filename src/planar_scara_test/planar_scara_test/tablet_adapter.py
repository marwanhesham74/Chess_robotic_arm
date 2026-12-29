"""Tablet feedback adapter for the original desktop console."""

import json
import math
import os
import subprocess
from pathlib import Path
import time

from PyQt5 import QtCore
from std_msgs.msg import String
from .system_health import SystemHealth
from .tablet_game_commands import TabletGameCommands


class TabletAdapter(QtCore.QObject):

    def __init__(self, window):

        super().__init__(window)

        self.window = window
        self.node = window.node
        self.health = SystemHealth(self.node)
        self.commands = TabletGameCommands(self)

        self.game_timer = QtCore.QTimer(self)
        self.game_timer.timeout.connect(
            self.commands.tick
        )
        self.game_timer.start(100)


        self.sid = None
        self.mode = None
        self.last_link = 0.0

        self.bridge_process = None
        self.bridge_request = None
        self.bridge_deadline = 0.0

        self.bridge_status_file = (
            Path.home() / ".cache/inno_chess/bridge_status.json"
        )

        self.workspace = Path(os.environ.get("INNO_WORKSPACE", Path(__file__).resolve().parents[3])).resolve()

        self.status_pub = self.node.create_publisher(
            String, "/chess/tablet/status", 10
        )

        self.state_pub = self.node.create_publisher(
            String, "/chess/state", 10
        )

        self.reply_pub = self.node.create_publisher(
            String, "/chess/tablet/reply", 20
        )

        self.link_sub = self.node.create_subscription(
            String,
            "/chess/tablet/link",
            self.on_link,
            10
        )

        self.request_sub = self.node.create_subscription(
            String,
            "/chess/tablet/request",
            self.on_request,
            10
        )

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.publish_feedback)
        self.timer.start(500)

        self.log_pub = self.node.create_publisher(
            String, "/chess/tablet/log", 20
        )

        self.log_cursor = self.window.logs.document().characterCount() - 1

        self.log_timer = QtCore.QTimer(self)
        self.log_timer.timeout.connect(self.publish_logs)
        self.log_timer.start(250)

        self.window.log("TABLET ADAPTER READY")

    @staticmethod
    def publish(pub, data):

        pub.publish(
            String(
                data=json.dumps(
                    data,
                    separators=(",", ":"),
                    allow_nan=False
                )
            )
        )

    def on_link(self, msg):

        try:
            data = json.loads(msg.data)

            if data.get("v") != 2:
                return

            sid = data.get("sid")

            if not isinstance(sid, str):
                return

            if data.get("online") is True:

                if sid != self.sid:
                    self.window.log("TABLET CONNECTED")

                self.sid = sid
                self.mode = data.get("mode")
                self.last_link = time.monotonic()

            elif sid == self.sid:

                self.sid = None
                self.window.log("TABLET DISCONNECTED")

        except (ValueError, TypeError, AttributeError):
            return

    def on_request(self, msg):

        try:
            data = json.loads(msg.data)

            if data.get("v") != 2:
                return

            if not self.sid:
                return

            if data.get("sid") != self.sid:
                return

            if type(data.get("id")) is not int:
                return

            request_id = data["id"]
            op = data.get("op")

            def reply(kind, **fields):
                self.publish(
                    self.reply_pub,
                    {
                        "v": 2,
                        "sid": self.sid,
                        "type": kind,
                        "id": request_id,
                        **fields
                    }
                )

            w = self.window


            if op == "start_bridge":

                if w.running or w.busy or w.worker.active:
                    reply("error", reason="Robot system busy")
                    return

                if w.execution.currentText() != "Hardware":
                    reply("error", reason="Select Hardware first")
                    return

                if self.bridge_request:
                    reply("error", reason="Bridge startup pending")
                    return

                if self.bridge_connected():
                    reply("ack")
                    reply("done")
                    return

                try:
                    self.start_bridge()
                except Exception as exc:
                    reply("error", reason=str(exc))
                    return

                self.bridge_request = dict(data)
                self.bridge_deadline = time.monotonic() + 90.0

                reply("ack")
                return

            if op in self.commands.manual.OPS:
                self.commands.queue(data)
                return

            if op in (
                "start", "move", "ai", "pause",
                "resume", "stop", "end", "sync", "restart"
            ):
                self.commands.queue(data)
                return
            
            if op != "set_mode":
                reply(
                    "error",
                    reason="Command not commissioned yet"
                )
                return

            if (
                w.running
                or w.busy
                or w.fault
                or w.restarting
                or w.worker.active
            ):
                reply(
                    "error",
                    reason="Mode change blocked"
                )
                return

            modes = {
                "game": "Game Only",
                "sim": "Simulation",
                "hardware": "Hardware"
            }

            value = data.get("value")

            if value not in modes:
                reply("error", reason="Invalid mode")
                return

            reply("ack")

            w.execution_mode = None
            w.execution.setCurrentText(modes[value])

            if w.execution.currentText() != modes[value]:
                reply("error", reason="Mode selection failed")
                return

            w.log("TABLET MODE: " + modes[value])

            self.publish_feedback()

            reply("done")

        except (ValueError, TypeError, AttributeError):
            return


    def bridge_connected(self):

        try:
            status = json.loads(
                self.bridge_status_file.read_text()
            )

            if status.get("state") != "CONNECTED":
                return False

            if status.get("connected") is not True:
                return False

            pid = int(status["supervisor_pid"])
            os.kill(pid, 0)

            cmdline = Path(
                f"/proc/{pid}/cmdline"
            ).read_bytes()

            if b"bridge_supervisor.py" not in cmdline:
                return False

            services = {
                name
                for name, types
                in self.node.get_service_names_and_types()
            }

            return all(
                f"/robot{arm}/arduino/motion_status" in services
                for arm in (1, 2)
            )

        except (OSError, ValueError, KeyError, TypeError):
            return False

    def start_bridge(self):

        if (
            self.bridge_process is not None
            and self.bridge_process.poll() is None
        ):
            return

        script = self.workspace / "src/scara_hardware_bridge/scara_hardware_bridge/bridge_supervisor.py"

        if not script.is_file():
            raise RuntimeError("Bridge supervisor missing")

        env = os.environ.copy()
        env["ROS_DOMAIN_ID"] = "42"
        env["PYTHONUNBUFFERED"] = "1"

        log_dir = self.workspace / "src/.workspace/tablet_logs"
        log_dir.mkdir(parents=True, exist_ok=True)

        with (log_dir / "bridge.log").open("a") as log:

            self.bridge_process = subprocess.Popen(
                ["python3", "-u", str(script)],
                cwd=str(self.workspace),
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True
            )

        self.window.log("TABLET: START BRIDGE REQUESTED")

    def check_bridge_request(self):

        request = self.bridge_request

        if not request:
            return

        if request["sid"] != self.sid:
            self.bridge_request = None
            return

        connected = self.bridge_connected()

        exited = (
            self.bridge_process is not None
            and self.bridge_process.poll() is not None
        )

        expired = time.monotonic() > self.bridge_deadline

        if not connected and not exited and not expired:
            return

        response = {
            "v": 2,
            "sid": request["sid"],
            "id": request["id"]
        }

        if connected:

            response["type"] = "done"

            self.window.log(
                "BRIDGE CONNECTED - HOME VERIFICATION REQUIRED"
            )

        else:

            response["type"] = "error"
            response["reason"] = "Bridge connection not confirmed"

            self.window.log(
                "BRIDGE NOT READY - CHECK SUPERVISOR LOG"
            )

        self.publish(self.reply_pub, response)
        self.bridge_request = None

    def publish_feedback(self):

        if not self.sid:
            return

        if time.monotonic() - self.last_link > 3.5:

            self.sid = None
            self.window.log("TABLET LINK TIMEOUT")
            return

        self.check_bridge_request()

        w = self.window

        execution = {
            "Game Only": "game",
            "Simulation": "sim",
            "Hardware": "hardware"
        }.get(
            w.execution_mode or w.execution.currentText(),
            "game"
        )

        names = [
            f"robot{arm}_joint{joint}"
            for arm in (1, 2)
            for joint in (1, 2, 3)
        ]

        fresh_joints = (
            time.monotonic() - w.joint_time < 1.0
            and all(
                name in w.joints
                and math.isfinite(w.joints[name])
                for name in names
            )
        )

        ros_nodes = {
            name
            for name, namespace
            in self.node.get_node_names_and_namespaces()
        }


        bridge_ready = self.bridge_connected()

        bridge_running = (
            self.bridge_process is not None
            and self.bridge_process.poll() is None
        )

        bridge_state = (
            "ready" if bridge_ready
            else "busy" if bridge_running
            else "offline"
        )

        health = self.health.snapshot(w)

        nodes = {
            "ros": "ready",
            "moveit": health["moveit"],
            "mega": health["mega"],
            "uno1": health["uno1"],
            "uno2": health["uno2"],
            "camera": "unknown",
            "engine": "unknown"
        }

        self.publish(
            self.status_pub,
            {
                "v": 2,
                "sid": self.sid,
                "mode": self.mode,
                "nodes": nodes,
                "health": {
                    "rviz": health["rviz"],
                    "controllers": health["controllers"],
                    "arms": [
                        {
                            "feedback": a["feedback"],
                            "model_home": a["model_home"],
                            "active": a["active"],
                            "home": (a["hardware"] or {}).get("home"),
                            "enabled": (a["hardware"] or {}).get("enabled"),
                            "busy": (a["hardware"] or {}).get("busy"),
                            "cancelled": (a["hardware"] or {}).get("cancelled")
                        }
                        for a in health["arms"].values()
                    ]
                },
                "caps": (
                    ["set_mode", "start_bridge",
                     "start", "move", "ai",
                     "pause", "resume", "stop",
                     "end", "sync"] + (
                        list(self.commands.manual.OPS)
                        if not w.running
                        and not w.busy
                        and not w.fault
                        and not w.cancelled
                        and not w.restarting
                        and not w.worker.active
                        and not self.commands.owner
                        else []
                    ) + (
                        ["restart"]
                        if not w.running
                        and not w.busy
                        and not w.fault
                        and not w.restarting
                        and not w.worker.active
                        and not w.sim_stopping
                        and not w.active_goals
                        else []
                    )
                    if w.execution.currentText() == "Simulation"
                    else self.hardware_capabilities()
                ),
                "exec": execution,
                "modes": ["sim", "hardware"]
            }
        )

        pending = w.game.pending

        self.publish(
            self.state_pub,
            {
                "sid": self.sid,
                "fen": w.game.board.fen(),
                "roles": self.commands.roles if self.commands.owner and w.running else None,
                "paused": bool(w.paused),
                "stopped": bool(w.cancelled),
                "grippers": (["UNKNOWN", "UNKNOWN"] if w.fault or w.cancelled else
                    [self.commands.manual.sim_gripper[a] for a in (1, 2)]
                    if execution == "sim" else
                    [self.health.fresh(f"gripper{a}") or "UNKNOWN" for a in (1, 2)]
                    if execution == "hardware" else None),
                "synchronized": (
                    not w.fault
                    and not w.busy
                    and (
                        execution != "sim"
                        or (
                            not w.worker.active
                            and not w.active_goals
                            and not w.sim_stopping
                            and not w.restarting
                            and not w.cancelled
                        )
                    )
                    and (
                        execution == "game"
                        or fresh_joints
                    )
                ),
                "blocked": bool(w.fault),
                "pending_move": (
                    pending.uci if pending else None
                )
            }
        )


    def hardware_capabilities(self):
        import os
        from .tablet_hardware_guard import require_hardware_ready

        w = self.window

        caps = ["set_mode", "start_bridge", "stop"]

        if w.execution.currentText() != "Hardware":
            return caps

        if os.environ.get(
            "INNO_HARDWARE_COMMISSIONED", "0"
        ) != "1":
            return caps

        if w.fault or w.cancelled or w.restarting:
            return caps

        report = self.health.snapshot(w)

        for key in (
            "mega", "uno1", "uno2",
            "moveit", "controllers", "rviz"
        ):
            if report.get(key) != "ready":
                return caps

        if w.running:
            if self.commands.owner != self.sid:
                if (
                    self.sid
                    and self.commands.owner
                    and w.paused
                    and not w.busy
                    and not w.worker.active
                    and not w.active_goals
                    and not w.game.pending
                    and all(
                        report["arms"][name].get("feedback")
                        and report["arms"][name].get("model_home")
                        for name in ("robot1", "robot2")
                    )
                ):
                    try:
                        require_hardware_ready(
                            w, self.health, 1, "cal",
                            allow_game=True
                        )
                    except Exception:
                        return caps

                    caps.append("sync")

                return caps

            caps.append("pause")

            if (
                w.busy
                or w.worker.active
                or w.active_goals
            ):
                return caps

            try:
                require_hardware_ready(
                    w, self.health, 1, "cal",
                    allow_game=True
                )
            except Exception:
                return caps

            caps.extend(["sync", "end"])

            if w.paused:
                caps.append("resume")
            else:
                caps.extend(["move", "ai"])

            return caps

        if self.commands.owner == self.sid and not w.running and not w.busy and not w.worker.active and not w.active_goals:
            # Completed owned match: End performs the full HOME/idle check.
            return caps + ["end"]

        if (
            w.busy
            or w.worker.active
            or w.active_goals
            or self.commands.owner
        ):
            return caps

        if not w.worker.ready:
            return caps

        if all(
            report["arms"][name].get("feedback")
            and report["arms"][name].get("model_home")
            and not report["arms"][name].get("active")
            and (
                report["arms"][name].get("hardware") or {}
            ).get("serial") is True
            and (
                report["arms"][name].get("hardware") or {}
            ).get("busy") is False
            for name in ("robot1", "robot2")
        ):
            caps.append("start")

        try:
            for arm in (1, 2):
                require_hardware_ready(
                    w, self.health, arm, "cal"
                )
        except Exception:
            return caps

        caps.extend([
            "plan",
            "execute",
            "plan_joints",
            "run_joints",
            "return_home",
            "gripper"
        ])

        from .tablet_hardware_guard import (
            require_hardware_restart
        )

        try:
            require_hardware_restart(w, self.health)
        except Exception:
            pass
        else:
            caps.append("restart")

        return caps


    def publish_logs(self):
        from PyQt5.QtGui import QTextCursor

        document = self.window.logs.document()
        end = max(0, document.characterCount() - 1)

        if self.log_cursor > end:
            self.log_cursor = 0

        cursor = QTextCursor(document)
        cursor.setPosition(self.log_cursor)
        cursor.movePosition(
            QTextCursor.End,
            QTextCursor.KeepAnchor
        )

        text = cursor.selectedText().replace("\u2029", "\n")
        self.log_cursor = end

        if not self.sid:
            return

        if time.monotonic() - self.last_link > 3.5:
            return

        for line in text.splitlines()[-12:]:
            line = line.strip()

            if not line:
                continue

            self.publish(
                self.log_pub,
                {
                    "v": 2,
                    "sid": self.sid,
                    "message": line[:120]
                }
            )
