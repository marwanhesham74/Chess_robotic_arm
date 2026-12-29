#!/usr/bin/env python3
"""INNO v2 laptop endpoint. Select the tablet adapter only. Never opens a Mega port."""
import argparse
import json
import math
import os
import re
import secrets
import time
from collections import deque
import serial
from .startup_manager import StartupManager

NOW = time.monotonic
NODES = ("ros", "moveit", "mega", "uno1", "uno2", "camera", "engine")
STATES = ("ready", "offline", "fault", "busy", "idle", "unknown")
OPS = (
    "restart",
    "start",
    "move",
    "ai",
    "pause",
    "resume",
    "stop",
    "end",
    "sync",
    "set_home",
    "return_home",
    "jog",
    "gripper",
    "plan",
    "execute",
    "set_mode","start_bridge","start_rviz",
    "plan_joints",
    "run_joints",
)
MANUAL = (
    "set_home",
    "return_home",
    "jog",
    "gripper",
    "plan",
    "execute",
    "plan_joints",
    "run_joints",
)
PIECES = ("hover", "pawn", "knight", "bishop", "rook", "queen", "king")
SCENARIOS = {
    "Standard game": "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1",
    "After c4 e5: g1f3": "rnbqkbnr/pppp1ppp/8/4p3/2P5/8/PP1PPPPP/RNBQKBNR w KQkq - 0 2",
    "Capture e4d5": "rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR w KQkq - 0 2",
    "Castling e1g1": "r3k2r/8/8/8/8/8/8/R3K2R w KQkq - 0 1",
    "En passant e5d6": "4k3/8/8/3pP3/8/8/8/4K3 w - d6 0 1",
    "Promotion a7a8q": "4k3/P7/8/8/8/8/8/4K3 w - - 0 1",
}
LEVELS = ("easy", "medium", "hard","strong","max")
HOME = [0.125579, math.pi / 2, 0.0]


def compact(data):
    return json.dumps(data, ensure_ascii=True, separators=(",", ":"), allow_nan=False)


def valid_cmd(d):
    op = d.get("op")
    if op not in OPS or type(d.get("id")) is not int or not 1 <= d["id"] <= 2147483647:
        return False
    keys = {"type", "sid", "v", "op", "id"}
    if op in ("move", "ai", *MANUAL):
        keys.add("arm")
        if type(d.get("arm")) is not int or d["arm"] not in (1, 2):
            return False
    if op in ("start", "move", "ai", "sync", "resume"):
        keys.add("fen")
        if (
            not re.fullmatch(r"[a-zA-Z0-9 /-]{15,120}", str(d.get("fen", "")))
            or len(str(d.get("fen")).split()) != 6
        ):
            return False
    if op == "restart":
        keys.add("confirmed")
        if d.get("confirmed") is not True:
            return False

    if op == "start":
        if "confirmed" in d:
            keys.add("confirmed")
            if d["confirmed"] is not True:
                return False

        if "levels" in d:
            keys.add("levels")
            if not isinstance(d["levels"],list) or len(d["levels"])!=2 or any(x not in LEVELS for x in d["levels"]):
                return False
        keys.update(("roles", "minutes", "level"))
        if (
            not isinstance(d.get("roles"), list)
            or len(d["roles"]) != 2
            or not all(x in ("ai", "human") for x in d["roles"])
        ):
            return False
        if (
            type(d.get("minutes")) is not int
            or d["minutes"] not in (0, 3, 5, 10, 15, 30)
            or d.get("level") not in LEVELS
        ):
            return False
    if op == "move":
        keys.add("uci")
        if not re.fullmatch("[a-h][1-8][a-h][1-8][qrbn]?", str(d.get("uci", ""))):
            return False
    if op == "ai":
        keys.add("level")
        if d.get("level") not in LEVELS:
            return False
    if op == "stop":
        keys.add("arm")
        if type(d.get("arm")) is not int or d["arm"] != 0:
            return False
    if op in ("plan", "execute"):
        keys.add("square")
        if not re.fullmatch("[a-h][1-8]", str(d.get("square", ""))):
            return False
    if op == "plan":
        # Optional manual-test options (defaults match the Qt panel).
        for k, ok in (
            ("piece", lambda v: v in PIECES),
            ("z", lambda v: type(v) is bool),
            ("gripper", lambda v: type(v) is bool),
            ("ik", lambda v: v in ("raw", "cal")),
            ("strict", lambda v: type(v) is bool),
            ("home", lambda v: type(v) is bool),
        ):
            if k in d:
                keys.add(k)
                if not ok(d[k]):
                    return False
    if op in ("plan_joints", "run_joints"):
        keys.update(("j2", "j3"))
        for k, lim in (("j2", 145), ("j3", 155)):
            v = d.get(k)
            if type(v) not in (int, float) or not -lim <= v <= lim:
                return False
        if op == "plan_joints":
            for k, ok in (
                ("ik", lambda v: v in ("raw", "cal")),
                ("strict", lambda v: type(v) is bool),
            ):
                if k in d:
                    keys.add(k)
                    if not ok(d[k]):
                        return False
    if op in ("execute", "run_joints"):
        keys.add("token")
        if not isinstance(d.get("token"), str) or not re.fullmatch(
            "[a-zA-Z0-9_-]{1,64}", d["token"]
        ):
            return False
    if op == "set_mode":
        keys.add("value")
        if d.get("value") not in ("game", "sim", "hardware"):
            return False
    if op == "gripper":
        keys.add("action")
        if d.get("action") not in ("open", "close"):
            return False
    if op == "jog":
        keys.update(("joint", "delta"))
        if (
            type(d.get("joint")) is not int
            or d["joint"] not in (1, 2, 3)
            or type(d.get("delta")) not in (int, float)
        ):
            return False
        if abs(d["delta"]) > 1 or not math.isclose(
            abs(d["delta"]), 0.005 if d["joint"] == 1 else math.pi / 36
        ):
            return False
    return keys == set(d)



def startup_motion_ready(report):

    if not isinstance(report, dict):
        return False

    health = report.get("health") or {}
    nodes = report.get("nodes") or {}
    arms = health.get("arms") or []

    return (
        nodes.get("moveit") == "ready"
        and health.get("rviz") == "ready"
        and health.get("controllers") == "ready"
        and len(arms) == 2
        and all(
            arm.get("feedback") is True
            and arm.get("active") is False
            for arm in arms
        )
    )


class Demo:
    """Deterministic protocol exercise. Does not load ROS or any motor interface."""

    def __init__(self, bridge):
        import chess

        self.chess = chess
        self.b = bridge
        self.board = chess.Board()
        self.roles = None
        self.exec = "sim"
        self.paused = False
        self.plan = self.operation = None
        self.q = HOME * 2
        self.heartbeat = self.telemetry = 0

    def lost(self):
        self.plan = self.operation = None
        self.paused = self.roles is not None

    def begin(self):
        self.heartbeat = self.telemetry = 0

    def state(self):
        self.b.emit(
            "state",
            fen=self.board.fen(),
            synced=True,
            blocked=False,
            pending=self.operation[2].uci() if self.operation else None,
        )

    def tick(self):
        t = NOW()
        if self.operation and t >= self.operation[0]:
            _, i, m = self.operation
            self.operation = None
            self.board.push(m)
            self.b.emit("done", id=i, uci=m.uci(), verified=True, fen=self.board.fen())
            self.state()
        if t >= self.heartbeat:
            self.heartbeat = t + 1
            # Demo capabilities exercise the UI independently of physical node health.
            self.b.emit(
                "status",
                nodes={k: "offline" for k in NODES},
                caps=[o for o in OPS if o != "start_bridge"],
                exec=self.exec,
                modes=["game", "sim"],
            )
            self.state()
        if t >= self.telemetry:
            self.telemetry = t + 0.2
            self.b.emit("joints", q=self.q)

    def command(self, d):
        op, i = d["op"], d["id"]

        def reject(message):
            self.b.emit("error", id=i, reason=message)

        if self.operation and op != "stop":
            return reject("Busy")
        if op == "start":
            if d["fen"] not in SCENARIOS.values():
                return reject("Unknown scenario position")
        elif "fen" in d and d["fen"] != self.board.fen():
            return reject("FEN differs from the laptop. Inspect the position.")
        if op in MANUAL and self.roles:
            return reject("Manual control locked")
        fields = {}
        if op == "start":
            if self.roles:
                return reject("Match already started")
            self.board = self.chess.Board(d["fen"])
            self.roles = d["roles"]
            self.paused = False
            fields = dict(verified=True, fen=self.board.fen())
        elif op in ("move", "ai"):
            a = 0 if self.board.turn else 1
            if (
                not self.roles
                or self.paused
                or a + 1 != d["arm"]
                or self.roles[a] != ("human" if op == "move" else "ai")
            ):
                return reject("Wrong turn, actor or game state")
            moves = sorted(self.board.legal_moves, key=lambda m: m.uci())
            if not moves:
                return reject("No legal moves")
            if op == "move":
                try:
                    m = self.board.parse_uci(d["uci"])
                except ValueError:
                    return reject("Illegal move")
            else:
                m = moves[0]
            self.operation = (NOW() + 0.85, i, m)
            self.b.emit("ack", id=i)
            self.b.emit("progress", id=i, stage="Demo - checking " + m.uci())
            self.state()
            return
        elif op == "start_rviz":
            if self.exec != "sim":
                return reject("Simulation only")
        elif op == "set_mode":
            if self.roles or d["value"] == "hardware":
                return reject("Mode change refused")
            self.exec = d["value"]
        elif op == "end":
            self.board.reset()
            self.paused = False
            self.roles = None
        elif op == "restart":
            if self.exec != "sim" or self.roles and not self.paused:
                return reject("Stop the demo match before restarting")
            if self.q != HOME * 2:
                return reject("Return demo arms HOME before restarting")
            self.board.reset()
            self.roles = None
            self.paused = False
            fields = dict(verified=True, fen=self.board.fen())
        elif op in ("stop", "pause"):
            self.operation = None
            self.paused = bool(self.roles)
        elif op in ("sync", "resume"):
            if op == "resume":
                if not self.roles:
                    return reject("No match to resume")
                self.paused = False
            fields = dict(verified=True, fen=self.board.fen())
        elif op in MANUAL:
            k = (d["arm"] - 1) * 3
            if op == "plan":
                key = secrets.token_hex(8)
                self.plan = (key, d["arm"], d["square"], NOW() + 30)
                fields = dict(token=key)
            elif op == "plan_joints":
                key = secrets.token_hex(8)
                self.plan = (key, d["arm"], (d["j2"], d["j3"]), NOW() + 30)
                fields = dict(token=key)
            elif op == "run_joints":
                if (
                    not self.plan
                    or self.plan[:3] != (d["token"], d["arm"], (d["j2"], d["j3"]))
                    or self.plan[3] <= NOW()
                ):
                    return reject("Invalid or expired plan")
                self.q[k + 1] = math.radians(d["j2"])
                self.q[k + 2] = math.radians(d["j3"])
            elif op == "execute":
                if (
                    not self.plan
                    or self.plan[:3] != (d["token"], d["arm"], d["square"])
                    or self.plan[3] <= NOW()
                ):
                    return reject("Invalid or expired plan")
            elif op == "jog":
                j = k + d["joint"] - 1
                value = self.q[j] + d["delta"]
                if not (
                    (0 <= value <= 0.126001) if j % 3 == 0 else abs(value) <= math.pi
                ):
                    return reject("Joint limit")
                self.q[j] = round(value, 8)
            elif op == "return_home":
                self.q[k : k + 3] = HOME
            elif op == "gripper":
                fields = {"grip": "OPEN" if d["action"] == "open" else "CLOSED"}
        if op not in ("plan", "plan_joints"):
            self.plan = None
        self.b.emit("ack", id=i)
        self.b.emit("done", id=i, **fields)
        self.state()


class ROS:
    """Wire transport only. The cell coordinator owns decisions and all acknowledgments."""

    def __init__(self, bridge):
        import rclpy
        from std_msgs.msg import String
        from sensor_msgs.msg import JointState
        from rclpy.qos import qos_profile_sensor_data

        self.b = bridge
        self.String = String
        self.rclpy = rclpy
        rclpy.init(args=[])
        self.create_ros_node()
        self.discovery_until = NOW() + 2.0
        self.startup = StartupManager()
        self.reset()

    def create_ros_node(self):
        from std_msgs.msg import String
        from sensor_msgs.msg import JointState
        from rclpy.qos import qos_profile_sensor_data

        n = self.node = self.rclpy.create_node("chess_tablet_bridge")
        self.req = n.create_publisher(String, "/chess/tablet/request", 10)
        self.link = n.create_publisher(String, "/chess/tablet/link", 10)
        n.create_subscription(String, "/chess/tablet/reply", self.reply, 20)
        n.create_subscription(String, "/chess/tablet/status", self.status, 10)
        n.create_subscription(String, "/chess/state", self.state, 10)
        n.create_subscription(
            String, "/chess/tablet/log", self.workcell_log, 20
        )
        n.create_subscription(
            JointState, "/joint_states", self.joints, qos_profile_sensor_data
        )
    def recreate_ros_node(self):
        self.node.destroy_node()
        self.bridge_health = None
        self.bridge_health_ready = False
        self.create_ros_node()
        print("ROS TABLET BRIDGE: NODE RECREATED", flush=True)

    def reset(self):
        self.q = {}
        self.report = None
        self.outstanding = None
        self.next_q = self.next_status = 0
        self.last_status = -1e9
        self.first_ack = False

    def report_link(self, online):
        self.link.publish(
            self.String(
                data=compact(dict(v=2, sid=self.b.sid, online=online, mode=self.b.mode))
            )
        )

    def lost(self):
        self.report_link(False)
        self.reset()

    def begin(self):
        self.reset()
        self.report_link(True)

    @staticmethod
    def obj(msg):
        try:
            d = json.loads(msg.data)
            return d if isinstance(d, dict) else {}
        except (ValueError, TypeError):
            return {}

    def workcell_log(self, msg):
        d = self.obj(msg)

        if (
            not self.b.sid
            or d.get("sid") != self.b.sid
            or d.get("v") != 2
        ):
            return

        message = d.get("message")

        if not isinstance(message, str):
            return

        message = message.strip()[:120]

        if message:
            self.b.emit("log", message=message)

    def reply(self, msg):
        d = self.obj(msg)
        if (
            type(d.get("id")) is not int
            or not self.b.sid
            or d.get("sid") != self.b.sid
            or d.get("v") != 2
            or not self.outstanding
            or d.get("id") != self.outstanding
        ):
            return
        kind = d.get("type")
        if kind not in ("ack", "progress", "done", "error"):
            return
        if kind in ("progress", "done") and not self.first_ack:
            return
        if kind == "ack":
            self.first_ack = True
        fields = {
            k: d[k]
            for k in ("id", "reason", "stage", "phase", "uci", "fen", "verified", "token", "grip")
            if k in d
        }
        if (
            kind == "done"
            and getattr(self, "outstanding_op", None) in ("restart", "end")
            and self.startup.mode in ("sim", "hardware")
        ):
            if d.get("verified") is not True or d.get("fen") != (
                "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/"
                "RNBQKBNR w KQkq - 0 1"
            ):
                self.b.emit(
                    "error", id=d["id"],
                    reason="HOME or board reset not verified"
                )
                self.outstanding = None
                return

            if not self.startup.running():
                self.b.emit(
                    "error", id=d["id"],
                    reason="External ROS session: close it manually"
                )
                self.outstanding = None
                return

            self.begin_session_shutdown(fields)
            return

        if self.b.emit(kind, **fields) and kind in ("done", "error"):
            self.outstanding = None

    def status(self, msg):
        d = self.obj(msg)
        nodes, caps = d.get("nodes"), d.get("caps")
        if not self.b.sid or d.get("sid") != self.b.sid or d.get("mode") != self.b.mode:
            return
        if not isinstance(nodes, dict) or not all(
            nodes.get(k) in STATES for k in NODES
        ):
            return
        if (
            not isinstance(caps, list)
            or len(caps) > len(OPS)
            or not all(c in OPS for c in caps)
        ):
            return
        extra = {}
        if d.get("exec") in ("game", "sim", "hardware"):
            extra["exec"] = d["exec"]
        if isinstance(d.get("modes"), list):
            extra["modes"] = [x for x in d["modes"] if x in ("game", "sim", "hardware")]
        self.report = dict(nodes={k: nodes[k] for k in NODES}, caps=caps, **extra)

        health = d.get("health")

        if isinstance(health, dict):

            self.report["health"] = health

        self.last_status = NOW()

    def state(self, msg):
        if getattr(self, "session_shutdown", None):
            return
        d = self.obj(msg)
        if (
            not self.b.sid
            or d.get("sid") != self.b.sid
            or not isinstance(d.get("fen"), str)
            or not all(isinstance(d.get(k), bool) for k in ("synchronized", "blocked"))
        ):
            return
        self.b.emit(
            "state",
            fen=d["fen"],
            synced=d["synchronized"],
            blocked=d["blocked"],
            pending=d.get("pending_move"),
            roles=d.get("roles"),
            paused=d.get("paused"),
            stopped=d.get("stopped"),
            grippers=d.get("grippers"),
        )

    def joints(self, msg):
        if getattr(self, "session_shutdown", None) or not (self.active() or self.workcell_present()):
            return
        if (
            not self.b.sid
            or len(msg.name) != len(msg.position)
            or len(set(msg.name)) != len(msg.name)
        ):
            return
        t = NOW()
        names = ["robot%d_joint%d" % (a, j) for a in [1, 2] for j in [1, 2, 3]]
        for key, val in zip(msg.name, msg.position):
            if key in names and math.isfinite(val):
                self.q[key] = (val, t)
        if t >= self.next_q and all(
            k in self.q and t - self.q[k][1] < 0.35 for k in names
        ):
            self.next_q = t + 0.075
            self.b.emit("joints", q=[round(self.q[k][0], 7) for k in names])

    def begin_session_shutdown(self, fields):
        import os
        import signal

        if getattr(self, "session_shutdown", None):
            return

        process = self.startup.process

        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
        except OSError as exc:
            self.b.emit(
                "error", id=fields["id"],
                reason="ROS shutdown failed: " + str(exc)
            )
            self.outstanding = None
            return

        self.session_shutdown = {
            "process": process,
            "fields": fields,
            "sid": self.b.sid,
            "started": NOW(),
            "terminated": False
        }

        self.b.emit(
            "progress", id=fields["id"],
            stage="HOME verified - closing previous ROS session",
            phase="closing"
        )

        print("RESTART: HOME VERIFIED", flush=True)
        print("RESTART: CLOSING OLD ROS SESSION", flush=True)

    def check_session_shutdown(self):
        import os
        import signal

        pending = getattr(self, "session_shutdown", None)
        if not pending:
            return

        process = pending["process"]
        elapsed = NOW() - pending["started"]

        names = {
            name for name, ns
            in self.node.get_node_names_and_namespaces()
        }

        try:
            os.killpg(process.pid, 0)
            group_alive = True
        except ProcessLookupError:
            group_alive = False
        except PermissionError:
            group_alive = True

        closed = (
            process.poll() is not None
            and not group_alive
            and "move_group" not in names
            and "rviz" not in names
            and "rviz2" not in names
            and "planar_interactive_controls" not in names
            and "controller_manager" not in names
        )

        if closed:
            self.recreate_ros_node()

            self.startup.process = None
            self.startup.pending = None
            self.session_shutdown = None

            self.report = None
            self.q = {}
            self.last_status = -1e9
            self.next_status = 0
            self.outstanding = None
            self.outstanding_op = None

            if (
                pending["sid"] == self.b.sid
                and not pending.get("timed_out", False)
            ):
                self.b.emit("done", **pending["fields"])
            if self.b.sid:
                self.emit_status()

            print("RESTART: OLD ROS SESSION CLOSED", flush=True)
            print("RESTART: MODE SELECTION AVAILABLE", flush=True)
            return

        if elapsed >= 30 and not pending["terminated"]:
            pending["terminated"] = True

            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            except OSError as exc:
                print("SHUTDOWN:", exc, flush=True)

        if (
            elapsed >= 45
            and not pending.get("timed_out", False)
        ):
            pending["timed_out"] = True
            self.outstanding = None
            self.outstanding_op = None

            if pending["sid"] == self.b.sid:
                self.b.emit(
                    "error",
                    id=pending["fields"]["id"],
                    reason=(
                        "Previous ROS session shutdown not verified. "
                        "New sessions remain locked until ROS closes."
                    )
                )

            print("RESTART: SHUTDOWN NOT VERIFIED", flush=True)

    def workcell_present(self):
        if self.startup.running():
            return True
        names = {name for name, ns in self.node.get_node_names_and_namespaces()}
        return bool(names & {"move_group", "rviz", "rviz2", "controller_manager",
                             "planar_interactive_controls", "chess_persistent_motion"})

    def lifecycle(self):
        if getattr(self, "session_shutdown", None):
            return "closing"
        if self.startup.pending:
            return "starting"
        if self.active():
            return "active"
        if self.workcell_present() or NOW() < getattr(self, "discovery_until", 0):
            return "unknown"
        return "idle"

    def active(self):
        return (
            self.report is not None
            and NOW() - self.last_status < 2.5
            and self.req.get_subscription_count() > 0
        )

    def tick(self):
        for _ in range(12):
            self.rclpy.spin_once(self.node, timeout_sec=0)

        self.check_session_shutdown()
        if self.startup.mode == "hardware":
            self.bridge_verified()

        self.check_startup()

        if self.b.sid and NOW() >= self.next_status:
            self.next_status = NOW() + 1
            self.report_link(True)
            self.emit_status()

    def emit_status(self):
        life = self.lifecycle()
        data = (
            self.report
            if life == "active"
            else dict(
                nodes={n: "unknown" for n in NODES},
                caps=["set_mode", "start_rviz", "start_bridge"],
                exec=self.startup.mode,
                modes=["sim", "hardware"]
            )
        )

        data = dict(data)

        data["lifecycle"] = life
        if life == "unknown":
            data["caps"] = ["stop"]
        if life in ("closing", "starting"):
            data["caps"] = ["stop"] if self.startup.mode == "hardware" or life == "starting" else []
        if life == "idle" and self.startup.mode == "hardware" and getattr(self, "bridge_health_ready", False):
            data["nodes"].update(mega="ready", uno1="ready", uno2="ready")
        if life == "active":

            data["caps"] = list(dict.fromkeys(
                data["caps"] + ["start_rviz", "start_bridge"]
            ))

        self.b.emit("status", **data)

    def bridge_verified(self):
        from planar_scara_test.system_health import SystemHealth

        if not self.startup.bridge_ready():
            self.bridge_health_ready = False
            return False

        monitor = getattr(self, "bridge_health", None)

        if monitor is None:
            monitor = SystemHealth(self.node)
            self.bridge_health = monitor

        monitor.poll()

        ready = True

        for arm in (1, 2):
            state = monitor.fresh(f"uno{arm}")

            if not isinstance(state, dict):
                ready = False
                continue

            if state.get("serial") is not True:
                ready = False

            if state.get("busy") is not False:
                ready = False

        if monitor.bridge_state() != "ready":
            ready = False

        previous = getattr(self, "bridge_health_ready", None)

        if previous != ready:
            print(
                "BRIDGE HEALTH:",
                "MEGA + UNO1 + UNO2 VERIFIED"
                if ready else "WAITING FOR HARDWARE STATUS",
                flush=True
            )

        self.bridge_health_ready = ready
        return ready

    def check_startup(self):

        pending = self.startup.pending

        if not pending:
            return

        if pending["sid"] != self.b.sid:

            self.startup.pending = None
            return

        names = {
            name for name, ns
            in self.node.get_node_names_and_namespaces()
        }

        kind = pending["kind"]

        if kind == "bridge":

            ready = self.bridge_verified()

            exited = (
                self.startup.bridge_process is not None
                and not self.startup.bridge_running()
            )

        else:

            ready = (
                self.startup.running()
                and self.active()
                and self.report.get("exec") == self.startup.mode
                and "move_group" in names
                and bool({"rviz", "rviz2"} & names)
                and self.report["nodes"].get("moveit") == "ready"
            )
            ready = ready and startup_motion_ready(self.report)

            if self.startup.mode == "hardware":

                ready = (
                    ready
                    and self.bridge_verified()
                    and self.report["nodes"].get("uno1") == "ready"
                    and self.report["nodes"].get("uno2") == "ready"
                )

            exited = not self.startup.running()

        if ready:

            self.startup.pending = None
            self.emit_status()
            self.b.emit("done", id=pending["id"])

        elif exited or NOW() >= pending["deadline"]:

            self.b.emit(
                "error",
                id=pending["id"],
                reason=f"{kind} startup not verified"
            )

            self.startup.pending = None

    def command(self, d):

        op = d["op"]
        request_id = d["id"]

        def error(reason):
            self.b.emit(
                "error",
                id=request_id,
                reason=reason
            )

        def ack():
            self.b.emit("ack", id=request_id)

        def done():
            self.b.emit("done", id=request_id)

        if getattr(self, "session_shutdown", None):
            return error("Previous ROS session is closing")

        if self.startup.pending:

            if op != "stop":
                return error("Startup in progress")

            pending = self.startup.pending

            if pending["kind"] != "ros" or self.startup.mode != "sim":
                return error(
                    "Hardware startup cancellation requires safe bridge shutdown"
                )

            if self.active():
                self.startup.pending = None

            elif self.startup.running():
                self.startup.pending = None
                ack()
                self.begin_session_shutdown({"id": request_id})
                return

            else:
                return error("Startup process state not verified")

        if op == "set_mode":

            value = d.get("value")

            if value not in ("sim", "hardware"):
                return error(
                    "Select Simulation or Hardware"
                )

            if self.startup.running():

                if value != self.startup.mode:
                    return error(
                        "Execution mode locked while ROS is running"
                    )

            if not self.active():

                if self.lifecycle() != "idle":
                    return error("Existing ROS workcell is not verified idle")
                self.startup.mode = value

                ack()
                done()
                return

        if op == "start_bridge":

            if self.startup.mode != "hardware":
                return error("Hardware mode required")

            try:

                self.startup.start_bridge()

            except Exception as exc:

                return error(str(exc))

            self.startup.pending = {
                "kind": "bridge",
                "id": request_id,
                "sid": self.b.sid,
                "deadline": NOW() + 90.0
            }

            ack()
            return

        if op == "start_rviz":

            names = {
                name for name, ns
                in self.node.get_node_names_and_namespaces()
            }

            if (
                "move_group" in names
                and not self.startup.running()
            ):
                if (self.active() and self.report.get("exec") == self.startup.mode
                        and startup_motion_ready(self.report) and bool({"rviz", "rviz2"} & names)
                        and self.startup.mode == "sim"):
                    ack()
                    done()
                    return
                return error("External ROS launch is not ready in the selected mode")

            if self.startup.mode == "hardware":

                if not self.bridge_verified():
                    return error(
                        "Arduino bridge or UNO services not ready"
                    )

            try:

                self.startup.launch()

            except Exception as exc:

                return error(str(exc))

            self.startup.pending = {
                "kind": "ros",
                "id": request_id,
                "sid": self.b.sid,
                "deadline": NOW() + 90.0
            }

            ack()
            return

        if op in ("restart", "end") and not self.startup.running():
            return error(
                "End or Restart requires a tablet-owned ROS session"
            )

        if op == "stop" and not self.active():
            return error("No active coordinator: STOP not verified")

        if d["op"] != "stop" and (
            not self.active() or d["op"] not in self.report["caps"]
        ):
            return self.b.emit(
                "error",
                id=d["id"],
                reason="Coordinator offline or capability unavailable",
            )
        if self.outstanding and op != "stop":
            return self.b.emit(
                "error", id=d["id"], reason="Unresolved previous request"
            )
        self.outstanding = d["id"]
        self.outstanding_op = op
        self.first_ack = False
        self.req.publish(self.String(data=compact(d)))

    def shutdown(self):
        self.startup.shutdown()
        self.node.destroy_node()
        if self.rclpy.ok():
            self.rclpy.shutdown()


class Bridge:
    def __init__(self, port, mode="demo", verbose=False):
        self.port, self.mode, self.verbose = port, mode, verbose
        self.sid = None
        self.seq = 0
        self.discard = False
        self.line = bytearray()
        self.old = deque(maxlen=32)
        self.backend = Demo(self) if mode == "demo" else ROS(self)

    def emit(self, kind, **fields):
        if not self.sid:
            return False
        try:
            line = compact(dict(v=2, sid=self.sid, type=kind, **fields)).encode("ascii")
        except (ValueError, TypeError):
            return False
        if len(line) > 1024:
            return False
        if self.verbose and kind not in ("joints", "status", "state"):
            print("TX", line.decode(), flush=True)
        if self.port.write(line + b"\n") != len(line) + 1:
            raise IOError("Short write")
        return True

    def expire(self):
        if self.sid:
            self.backend.lost()
            self.old.append(self.sid)
            self.sid = None

    def message(self, raw):
        try:
            d = json.loads(raw.decode("ascii"))
        except (UnicodeError, ValueError, RecursionError):
            return
        if not isinstance(d, dict) or d.get("v") != 2:
            return
        tag = d.get("sid")
        if not isinstance(tag, str) or not re.fullmatch("[0-9a-f]{16}", tag):
            return
        if self.verbose and d.get("type") != "ping":
            print("RX", raw.decode(), flush=True)
        if d.get("type") == "hello" and d.get("client") == "INNO_CHESS":
            if tag in self.old:
                return
            if tag != self.sid:
                self.expire()
                self.sid, self.seq = tag, 0
                self.backend.begin()
            self.last = NOW()
            self.emit("ready", peer="laptop", mode=self.mode)
        elif tag == self.sid:
            if d.get("type") == "ping":
                self.last = NOW()
            elif d.get("type") == "cmd" and valid_cmd(d) and d["id"] > self.seq:
                self.seq = d["id"]
                self.backend.command(d)

    def poll(self):
        if self.sid and NOW() - self.last >= 3.5:
            self.expire()
        for ch in self.port.read(min(4096, self.port.in_waiting or 1)):
            if ch == 10:
                line = self.line.removesuffix(b"\r")
                if (
                    not self.discard
                    and len(line) <= 1024
                    and all(32 <= v <= 126 for v in line)
                ):
                    self.message(line)
                self.line.clear()
                self.discard = False
            elif len(self.line) < 1025:
                self.line.append(ch)
            else:
                self.discard = True
        if self.sid or self.mode != "demo":
            self.backend.tick()

    def run(self):
        try:
            while True:
                self.poll()
        finally:
            self.expire()
            if self.mode != "demo":
                self.backend.shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "--port", required=True, help="Tablet-side link on the laptop, NEVER the Mega"
    )
    ap.add_argument("--mode", choices=("demo", "ros", "hardware"), default="ros")
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()
    other = os.environ.get("SCARA_MEGA_PORT")
    if other and os.path.realpath(other) == os.path.realpath(args.port):
        ap.error("Tablet and Mega need different ports")
    with serial.Serial(
        args.port, 115200, timeout=0.012, write_timeout=0.4, exclusive=True
    ) as port:
        print("INNO v2", args.mode, port.name, "waiting for hello", flush=True)
        try:
            Bridge(port, args.mode, args.verbose).run()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
