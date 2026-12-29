"""Read-only health monitoring for the chess workcell."""

import json
import math
import os
import time

from pathlib import Path

from std_srvs.srv import Trigger
from controller_manager_msgs.srv import ListControllers
from moveit_msgs.srv import GetStateValidity


class SystemHealth:

    def __init__(self, node):

        self.node = node

        self.clients = {
            "controllers": node.create_client(
                ListControllers,
                "/controller_manager/list_controllers"
            ),

            "uno1": node.create_client(
                Trigger,
                "/robot1/arduino/motion_status"
            ),

            "uno2": node.create_client(
                Trigger,
                "/robot2/arduino/motion_status"
            ),
            "gripper1": node.create_client(Trigger, "/robot1/arduino/gripper_status"),
            "gripper2": node.create_client(Trigger, "/robot2/arduino/gripper_status")
        }

        self.moveit = node.create_client(
            GetStateValidity,
            "/check_state_validity"
        )

        self.requests = {}
        self.results = {}
        self.last_poll = 0.0

    def poll(self):

        now = time.monotonic()

        for key, item in list(self.requests.items()):

            future, started = item

            if future.done():

                try:

                    response = future.result()

                    if key == "controllers":

                        value = {
                            c.name: c.state
                            for c in response.controller
                        }

                    else:

                        if not response.success:
                            raise RuntimeError(response.message)

                        if key.startswith("gripper"):
                            value = response.message.strip().upper()
                            if value not in ("OPEN", "CLOSED", "UNKNOWN"):
                                raise ValueError("Invalid gripper status")
                        else:
                            value = json.loads(response.message)
                            if not isinstance(value, dict):
                                raise ValueError("Invalid status")

                    self.results[key] = (now, value)

                except Exception:

                    self.results.pop(key, None)

                self.requests.pop(key, None)

            elif now - started > 2.0:

                future.cancel()
                self.requests.pop(key, None)
                self.results.pop(key, None)

        if now - self.last_poll < 1.0:
            return

        self.last_poll = now

        for key, client in self.clients.items():

            if key in self.requests:
                continue

            if not client.service_is_ready():

                self.results.pop(key, None)
                continue

            request = (
                ListControllers.Request()
                if key == "controllers"
                else Trigger.Request()
            )

            try:

                future = client.call_async(request)

                self.requests[key] = (future, now)

            except Exception:

                self.results.pop(key, None)

    def fresh(self, key):

        item = self.results.get(key)

        if item is None:
            return None

        stamp, value = item

        if time.monotonic() - stamp > 3.0:
            return None

        return value

    def bridge_state(self):

        path = (
            Path.home()
            / ".cache/inno_chess/bridge_status.json"
        )

        try:

            data = json.loads(path.read_text())

            pid = int(data["supervisor_pid"])

            os.kill(pid, 0)

            command = Path(
                f"/proc/{pid}/cmdline"
            ).read_bytes()

            if b"bridge_supervisor.py" not in command:
                return "offline"

            if (
                data.get("state") == "CONNECTED"
                and data.get("connected") is True
            ):
                return "ready"

            if data.get("state") == "STOPPED":
                return "offline"

            return "busy"

        except Exception:

            return "offline"

    def snapshot(self, window):

        self.poll()

        names = {
            name
            for name, namespace
            in self.node.get_node_names_and_namespaces()
        }

        controllers = self.fresh("controllers") or {}

        required = (
            "joint_state_broadcaster",
            "robot1_controller",
            "robot2_controller"
        )

        controllers_ready = all(
            controllers.get(name) == "active"
            for name in required
        )

        result = {
            "ros": "ready",

            "rviz": (
                "ready" if {"rviz", "rviz2"} & names
                else "offline"
            ),

            "moveit": (
                "ready"
                if (
                    "move_group" in names
                    and self.moveit.service_is_ready()
                    and controllers_ready
                )
                else "unknown"
                if "move_group" in names
                else "offline"
            ),

            "controllers": (
                "ready" if controllers_ready
                else "unknown"
                if controllers
                else "offline"
            ),

            "mega": self.bridge_state()
        }

        arms = {}

        for arm in (1, 2):

            prefix = f"robot{arm}"
            key = f"uno{arm}"

            hardware = self.fresh(key)

            if hardware is None:

                result[key] = "unknown"

            elif hardware.get("serial") is not True:

                result[key] = "offline"

            elif hardware.get("busy") is True:

                result[key] = "busy"

            else:

                result[key] = "ready"

            joint_names = [
                f"{prefix}_joint{j}"
                for j in (1, 2, 3)
            ]

            fresh = (
                time.monotonic() - window.joint_time < 1.0
                and all(
                    name in window.joints
                    and math.isfinite(window.joints[name])
                    for name in joint_names
                )
            )

            q = (
                [window.joints[n] for n in joint_names]
                if fresh else None
            )

            model_home = (
                fresh
                and abs(q[0] - 0.125579) < 0.0001
                and abs(q[1] - math.pi / 2) < math.radians(0.5)
                and abs(q[2]) < math.radians(0.5)
            )

            active = bool(
                window.worker.active
                and window.arm == prefix
            )

            arms[prefix] = {
                "controller": controllers.get(
                    f"{prefix}_controller",
                    "unknown"
                ),

                "feedback": fresh,

                "model_home": bool(model_home),

                "active": active,

                "hardware": hardware,

                "q": q
            }

        result["arms"] = arms

        return result
