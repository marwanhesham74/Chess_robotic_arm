"""Real local TCP sockets; process restart/reconnect without ADB or ROS."""
import json
import socket
import subprocess
import sys
import time
from pathlib import Path
from contextlib import contextmanager
import pytest
from test_bridge import api

LISTENER=Path(__file__).resolve().parents[1]/"laptop/adb_listener.py"
@contextmanager
def server(port):
    code=f"import adb_listener as a; a.ADDRESS=('127.0.0.1',{port}); a.serve('demo',False)"
    p=subprocess.Popen([sys.executable,"-u","-c",code],cwd=LISTENER.parent,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
    try:
        assert p.stdout.readline().startswith("READY")
        yield
    finally:
        p.terminate()
        p.wait(timeout=5)
        p.stdout.close()

def test_five_tcp_reconnects_and_listener_restart():
    with socket.socket() as reserve:
        reserve.bind(("127.0.0.1",0)); port=reserve.getsockname()[1]
    for restart in range(2):
        with server(port):
            for n in range(5):
                sid=f"{restart*5+n+1:016x}"
                with socket.create_connection(("127.0.0.1",port),timeout=3) as client:
                    f=client.makefile("rb")
                    hello=api.compact(dict(v=2,sid=sid,type="hello",client="INNO_CHESS"))+"\n"
                    client.sendall(hello[:17].encode());client.sendall(hello[17:].encode())
                    m=json.loads(f.readline());assert m["type"]=="ready" and m["sid"]==sid
                    status=json.loads(f.readline());assert status["type"]=="status"
                    f.close()
