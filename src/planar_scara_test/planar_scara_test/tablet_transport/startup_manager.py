"""Process management for the existing chess workcell.

This module does not generate robot motion commands.
"""

import json
import os
import signal
import subprocess
import time

from pathlib import Path


class StartupManager:

    def __init__(self):

        self.root = Path(os.environ.get("INNO_WORKSPACE", Path(__file__).resolve().parents[4])).resolve()

        self.process = None
        self.bridge_process = None

        self.mode = "sim"
        self.pending = None

        self.logs = self.root / "src/.workspace/tablet_logs"
        self.logs.mkdir(parents=True, exist_ok=True)

        self.bridge_status_file = (
            Path.home()
            / ".cache/inno_chess/bridge_status.json"
        )

    @staticmethod
    def alive(process):

        return (
            process is not None
            and process.poll() is None
        )

    def running(self):

        return self.alive(self.process)

    def bridge_running(self):

        return self.alive(self.bridge_process)

    def bridge_status(self):

        try:

            data = json.loads(
                self.bridge_status_file.read_text()
            )

            pid = int(data["supervisor_pid"])

            os.kill(pid, 0)

            cmdline = Path(
                f"/proc/{pid}/cmdline"
            ).read_bytes()

            if b"bridge_supervisor.py" not in cmdline:
                return {}

            return data

        except (
            OSError,
            ValueError,
            KeyError,
            TypeError
        ):

            return {}

    def bridge_ready(self):

        data = self.bridge_status()

        return (
            data.get("state") == "CONNECTED"
            and data.get("connected") is True
        )

    def environment(self):

        env = os.environ.copy()

        env["INNO_WORKSPACE"] = str(self.root)
        env["ROS_DOMAIN_ID"] = "42"
        env["PYTHONUNBUFFERED"] = "1"

        return env

    def spawn(self, command, filename, env):

        with (self.logs / filename).open("a") as log:

            return subprocess.Popen(
                command,
                cwd=str(self.root),
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True
            )

    def start_bridge(self):

        if self.mode != "hardware":

            raise RuntimeError(
                "Hardware mode required"
            )

        if self.bridge_running():
            return

        existing = self.bridge_status()

        if existing:

            if existing.get("state") != "STOPPED":
                return

        script = self.root / "src/scara_hardware_bridge/scara_hardware_bridge/bridge_supervisor.py"

        if not script.is_file():

            raise RuntimeError(
                "Bridge supervisor not found"
            )

        self.bridge_process = self.spawn(
            ["python3", "-u", str(script)],
            "bridge.log",
            self.environment()
        )

        print(
            "TABLET STARTUP: BRIDGE STARTED",
            flush=True
        )

    def launch(self):

        if self.running():
            return

        if self.mode not in ("sim", "hardware"):

            raise RuntimeError(
                "Invalid ROS execution mode"
            )

        if (
            self.mode == "hardware"
            and not self.bridge_ready()
        ):

            raise RuntimeError(
                "Arduino bridge is not ready"
            )

        env = self.environment()

        env["INNO_TABLET_EXECUTION"] = self.mode

        self.process = self.spawn(
            [
                "ros2",
                "launch",
                "planar_scara_test",
                "chess_game.launch.py"
            ],
            "launch.log",
            env
        )

        print(
            f"TABLET STARTUP: ROS LAUNCH STARTED ({self.mode})",
            flush=True
        )

    @staticmethod
    def stop_process(process):
        if process is None:
            return

        def group_alive():
            try:
                os.killpg(process.pid, 0)
                return True
            except ProcessLookupError:
                return False
            except PermissionError:
                return True

        for sig, timeout in ((signal.SIGINT, 30), (signal.SIGTERM, 10)):
            process.poll()
            if not group_alive():
                return
            try:
                os.killpg(process.pid, sig)
            except ProcessLookupError:
                return
            except OSError as exc:
                print("STARTUP: Process shutdown error", exc, flush=True)
                return
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                process.poll()
                if not group_alive():
                    return
                time.sleep(0.1)
        print("STARTUP: Process group shutdown not confirmed", flush=True)

    def shutdown(self):

        # Only processes owned by this manager.
        # This is process cleanup, not a robot STOP command.

        self.stop_process(self.process)

        self.stop_process(self.bridge_process)
