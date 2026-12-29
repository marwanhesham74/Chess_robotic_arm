"""Lifecycle regressions using real relay code, fake ROS graph/processes (no motors)."""
import json
import os
import signal
from types import SimpleNamespace as O
from test_bridge import api, Port, Pub

SID = "0123456789abcdef"
FEN = "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1"

def relay(names=(), running=False):
    p = Port()
    bridge = api.Bridge.__new__(api.Bridge)
    bridge.sid, bridge.port, bridge.mode, bridge.verbose = SID, p, "ros", False
    r = api.ROS.__new__(api.ROS)
    r.b, r.String, r.req, r.link = bridge, O, Pub(), Pub()
    r.node = O(get_node_names_and_namespaces=lambda: [(name, "/") for name in names])
    r.startup = O(mode="sim", pending=None, running=lambda: running, process=None)
    r.reset()
    return r, p

def test_explicit_idle_status_and_stale_workcell():
    r, p = relay()
    r.emit_status()
    assert p.tx[-1]["lifecycle"] == "idle"
    assert "start" not in p.tx[-1]["caps"]
    r, p = relay(["controller_manager"])
    r.emit_status()
    assert p.tx[-1]["lifecycle"] == "unknown"
    r.command({"op":"set_mode","id":1,"value":"hardware"})
    assert p.tx[-1]["type"] == "error"
    assert r.startup.mode == "sim"

def test_stop_cannot_replace_verified_shutdown():
    r, p = relay(["rviz"], True)
    r.outstanding = 16
    r.session_shutdown = {"sid": SID}
    r.command({"op":"stop","id":17,"arm":0})
    assert p.tx[-1]["type"] == "error"
    assert r.outstanding == 16
    assert p.tx[-1]["reason"] == "Previous ROS session is closing"
    r.emit_status()
    assert p.tx[-1]["lifecycle"] == "closing"
    assert "start" not in p.tx[-1]["caps"]

def test_hardware_mode_without_mega_does_not_start_rviz():
    r, p = relay()
    r.command({"op":"set_mode","id":1,"value":"hardware"})
    assert r.startup.mode == "hardware"
    r.bridge_verified = lambda: False
    r.command({"op":"start_rviz","id":2})
    assert p.tx[-1]["type"] == "error"
    assert "Arduino" in p.tx[-1]["reason"]
    assert r.startup.pending is None

def test_end_and_restart_wait_for_process_and_graph(monkeypatch):
    for op in ("end","restart"):
        names = ["rviz2","controller_manager"]
        r,p = relay(names, True)
        process = O(pid=777, poll=lambda: None)
        r.startup.process = process
        r.outstanding, r.outstanding_op, r.first_ack = 11, op, True
        sent = []
        monkeypatch.setattr(os,"killpg",lambda pid,sig: sent.append((pid,sig)))
        r.reply(O(data=json.dumps(dict(v=2,sid=SID,id=11,type="done",fen=FEN,verified=True))))
        assert p.tx[-1]["phase"] == "closing"
        assert sent == [(777,signal.SIGINT)]
        assert r.session_shutdown
        r.check_session_shutdown()
        assert r.session_shutdown
        process.poll = lambda: 0
        def gone(pid,sig):
            raise ProcessLookupError()
        monkeypatch.setattr(os,"killpg",gone)
        r.check_session_shutdown()
        assert r.session_shutdown, "ROS graph still present"
        names.clear()
        r.startup.running = lambda: False
        recreated = []
        r.recreate_ros_node = lambda: recreated.append(True)
        r.check_session_shutdown()
        assert not r.session_shutdown and recreated
        assert p.tx[-2]["type"] == "done"
        assert p.tx[-2]["id"] == 11
        assert p.tx[-1]["lifecycle"] == "idle"

def test_unsafe_end_never_kills_launch():
    r,p = relay(["rviz"], True)
    r.outstanding,r.outstanding_op,r.first_ack=9,"end",True
    r.reply(O(data=json.dumps(dict(v=2,sid=SID,id=9,type="done",fen=FEN,verified=False))))
    assert p.tx[-1]["type"]=="error"
    assert not getattr(r,"session_shutdown",None)

def test_coordinator_end_verifies_home_before_reset():
    import sys
    from pathlib import Path
    import chess
    sys.path.insert(0,str(Path(__file__).resolve().parents[3]/"src/planar_scara_test"))
    from planar_scara_test.tablet_game_commands import TabletGameCommands
    for running in (True,False): # explicit end and natural game completion
        for home in (True,False):
            board=chess.Board();board.push_uci("e2e4")
            w=O(running=running,busy=False,worker=O(active=False),execution=O(currentText=lambda:"Simulation"),
                fault=False,restarting=False,cancelled=False,active_goals=set(),
                game=O(board=board,pending=None),at_home=lambda:home,motion_generation=0)
            def reset():
                w.running=False
                w.game.board.reset()
            w.finish_restart=reset
            replies=[]
            ad=O(window=w,sid=SID,reply_pub=None,publish=lambda pub,d:replies.append(d))
            c=TabletGameCommands(ad);c.owner=SID
            c.queue({"op":"end","id":1,"sid":SID})
            if home:
                c.execute(c.request)
                assert replies[-1]["verified"] and replies[-1]["fen"]==FEN
                assert c.owner is None
            else:
                import pytest
                with pytest.raises(RuntimeError,match="HOME"):
                    c.execute(c.request)
                assert w.game.board.fen()!=FEN and c.owner==SID
