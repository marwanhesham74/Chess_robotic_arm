"""Local USB ADB Reverse endpoint for INNO Chess v2 frames."""
import argparse
import os
import shutil
import subprocess
import socket
import time
from .chess_tablet_bridge import Bridge

ADDRESS = ("127.0.0.1", 8765)


class Stream:
    in_waiting = 4096

    def __init__(self, client):
        self.client = client
        client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        client.settimeout(.015)

    def read(self, size):
        try:
            data = self.client.recv(size)
        except socket.timeout:
            return b""
        if not data:
            raise ConnectionError("Tablet disconnected")
        return data

    def write(self, data):
        self.client.settimeout(.4)
        try:
            self.client.sendall(data)
            return len(data)
        finally:
            self.client.settimeout(.015)


def session(bridge, client):
    bridge.line.clear()
    bridge.discard = False
    bridge.port = Stream(client)
    deadline = time.monotonic() + 8
    try:
        while True:
            bridge.poll()
            if bridge.sid:
                deadline = time.monotonic() + 3.5
            elif time.monotonic() >= deadline:
                return
    finally:
        bridge.expire()
        bridge.port = None


def ensure_reverse():
    adb = shutil.which("adb")
    if not adb:
        return
    target = ["-s", os.environ["ANDROID_SERIAL"]] if os.environ.get("ANDROID_SERIAL") else ["-d"]
    try:
        # Refresh only our established reverse mapping while no client is active.
        subprocess.run([adb, *target, "reverse", "tcp:8765", "tcp:8765"],
                       timeout=2, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except (OSError, subprocess.TimeoutExpired):
        pass


def serve(mode, verbose, adb_reverse=False):
    with socket.create_server(ADDRESS, backlog=1) as server:
        server.settimeout(.2)
        bridge = Bridge(None, mode, verbose)
        print("READY | 127.0.0.1:8765 |", mode, "| Tap Connect", flush=True)
        next_reverse = 0
        try:
            while True:
                if adb_reverse and time.monotonic() >= next_reverse:
                    ensure_reverse()
                    next_reverse = time.monotonic() + 5
                try:
                    client, _ = server.accept()
                except socket.timeout:
                    if mode != "demo":
                        bridge.backend.tick()
                    continue
                with client:
                    print("Tablet connected", flush=True)
                    try:
                        session(bridge, client)
                    except OSError as exc:
                        print("Link closed:", exc, flush=True)
                    print("Waiting for Connect", flush=True)
        finally:
            if mode != "demo":
                bridge.backend.shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=["ros", "hardware", "demo"], default="ros")
    parser.add_argument("--verbose", action="store_true")
    parser.add_argument("--adb-reverse", action="store_true")
    args = parser.parse_args()
    try:
        serve(args.mode, args.verbose, args.adb_reverse)
    except KeyboardInterrupt:
        pass
