#!/usr/bin/env python3

import os
import sys
import json
import time
import signal
import fcntl
import subprocess
import threading
from pathlib import Path

from serial.tools import list_ports


ROOT = Path(os.environ.get("INNO_WORKSPACE", Path(__file__).resolve().parents[3]))

MEGA_VID = 0x2341
MEGA_PID = 0x0042
MEGA_SERIAL = "24238313635351910130"

PREFERRED_PORT = "/dev/ttyACM0"

RUNTIME_DIR = Path.home() / ".cache" / "inno_chess"

STATUS_FILE = RUNTIME_DIR / "bridge_status.json"
LOCK_FILE = RUNTIME_DIR / "bridge.lock"

STOP_REQUESTED = threading.Event()

STATUS_LOCK = threading.Lock()

ROS_SETUP = Path(os.environ.get("SCARA_ROS_SETUP", "/opt/ros/humble/setup.bash"))
WS_SETUP = ROOT / "src/.workspace/install/local_setup.bash"


def log(message):

    print(
        f"[BRIDGE SUPERVISOR] {message}",
        flush=True
    )


def shutdown(signum, frame):

    STOP_REQUESTED.set()


def publish_status(state, port=None, detail=""):

    data = {
        "state": state,
        "connected": state == "CONNECTED",
        "port": port,
        "home_verification_required": True,
        "detail": detail,
        "timestamp": time.time(),
        "supervisor_pid": os.getpid()
    }

    with STATUS_LOCK:

        temporary = STATUS_FILE.with_suffix(".tmp")

        temporary.write_text(
            json.dumps(data, indent=2)
        )

        temporary.replace(STATUS_FILE)


def discover_mega():

    matches = sorted({
        p.device
        for p in list_ports.comports()
        if (
            p.vid == MEGA_VID
            and p.pid == MEGA_PID
            and p.serial_number == MEGA_SERIAL
        )
    })

    if len(matches) != 1:
        return None

    if PREFERRED_PORT in matches:
        return PREFERRED_PORT

    return matches[0]


def bridge_environment(port):

    env = os.environ.copy()

    env.update({
        "ROS_DOMAIN_ID": "42",
        "SCARA_MEGA_PORT": port,
        "SCARA_BRIDGE_MODE": "HARDWARE",
        "SCARA_ENABLE_BOTH_Z": "1",
        "SCARA_FINAL_ANGLE": "1",
        "SCARA_IK_MODE": "CALIBRATED",
        "PYTHONUNBUFFERED": "1"
    })

    return env


def acquire_lock():

    RUNTIME_DIR.mkdir(
        parents=True,
        exist_ok=True
    )

    lock = LOCK_FILE.open("a+")

    try:

        fcntl.flock(
            lock.fileno(),
            fcntl.LOCK_EX | fcntl.LOCK_NB
        )

    except BlockingIOError:

        lock.close()

        raise RuntimeError(
            "Another bridge supervisor is running"
        )

    return lock


def start_bridge(port):

    log(f"CONNECTING: {port}")

    publish_status("CONNECTING", port)

    command = """
set -e

source "$1"
source "$2"

exec ros2 run scara_hardware_bridge \
arduino_bridge_node \
--ros-args -p detailed_logging:=true
"""

    return subprocess.Popen(
        [
            "bash",
            "-c",
            command,
            "bridge",
            str(ROS_SETUP),
            str(WS_SETUP)
        ],
        cwd=str(ROOT),
        env=bridge_environment(port),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
        start_new_session=True
    )


def monitor_output(process, ready, fault):

    try:

        for line in process.stdout:

            print(line, end="", flush=True)

            if line.strip() == "BRIDGE_CONNECTION_READY":

                ready.set()

            elif line.strip() == "BRIDGE_INTERNAL_FAULT":

                fault.set()

    finally:

        process.stdout.close()


def stop_bridge(process):

    if process is None:
        return

    if process.poll() is not None:
        return

    log("STOPPING BRIDGE PROCESS")

    for sig, timeout in (
        (signal.SIGINT, 25),
        (signal.SIGTERM, 5),
        (signal.SIGKILL, 5)
    ):

        try:

            os.killpg(process.pid, sig)

            process.wait(timeout=timeout)

            return

        except ProcessLookupError:

            return

        except subprocess.TimeoutExpired:

            continue

    raise RuntimeError(
        "Bridge process did not terminate"
    )


def main():

    if not ROS_SETUP.is_file():
        raise RuntimeError("ROS Humble setup missing")

    if not WS_SETUP.is_file():
        raise RuntimeError("Workspace setup missing")

    lock = acquire_lock()

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)

    process = None
    reader = None

    retry_delay = 2

    log("AUTOMATIC MEGA DISCOVERY ENABLED")

    try:

        while not STOP_REQUESTED.is_set():

            port = discover_mega()

            if port is None:

                publish_status("WAITING_FOR_MEGA")

                log("WAITING FOR REGISTERED MEGA")

                STOP_REQUESTED.wait(3)

                continue

            log(f"MEGA IDENTIFIED: {port}")

            ready = threading.Event()
            fault = threading.Event()

            process = start_bridge(port)

            reader = threading.Thread(
                target=monitor_output,
                args=(process, ready, fault),
                daemon=True
            )

            reader.start()

            startup_deadline = time.monotonic() + 30

            connected = False
            reason = ""

            while not STOP_REQUESTED.is_set():

                if discover_mega() != port:

                    reason = "USB CONNECTION LOST OR CHANGED"
                    break

                if fault.is_set():

                    reason = "INTERNAL COMMUNICATION FAULT"
                    break

                if process.poll() is not None:

                    reason = "BRIDGE PROCESS EXITED"
                    break

                if ready.is_set() and not connected:

                    connected = True
                    retry_delay = 2

                    publish_status("CONNECTED", port)

                    log("BOTH ROBOTS VERIFIED")
                    log("HOME VERIFICATION REQUIRED")

                if (
                    not connected
                    and time.monotonic() > startup_deadline
                ):

                    reason = "BRIDGE STARTUP TIMEOUT"
                    break

                STOP_REQUESTED.wait(0.5)

            publish_status(
                "STOPPING" if STOP_REQUESTED.is_set()
                else "RECOVERING",
                port,
                reason
            )

            if reason:
                log(reason)

            stop_bridge(process)

            reader.join(timeout=3)

            if reader.is_alive():
                raise RuntimeError(
                    "Bridge output reader did not terminate"
                )

            process = None
            reader = None

            if STOP_REQUESTED.is_set():
                break

            log("PREVIOUS MOTION WILL NOT BE RESUMED")
            log("HOME VERIFICATION REQUIRED")
            log(f"RETRY IN {retry_delay} SECONDS")

            STOP_REQUESTED.wait(retry_delay)

            retry_delay = min(
                retry_delay * 2,
                15
            )

    finally:

        try:

            stop_bridge(process)

            if reader is not None:
                reader.join(timeout=3)

        finally:

            publish_status("STOPPED")

            lock.close()

            log("SUPERVISOR STOPPED")


if __name__ == "__main__":

    if "--discover-only" in sys.argv:

        port = discover_mega()

        if port:
            print(f"MEGA FOUND: {port}")
            sys.exit(0)

        print("REGISTERED MEGA NOT FOUND")
        sys.exit(1)

    try:

        main()

    except Exception as exc:

        log(f"ERROR: {exc}")

        sys.exit(1)
