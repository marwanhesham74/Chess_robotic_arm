"""Run without ROS. Fake the ROS publishers only, using the real relay callbacks."""

import json, sys, unittest
from types import SimpleNamespace as Obj
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "laptop"))
import chess_tablet_bridge as api


class Port:
    def __init__(self):
        self.rx = bytearray()
        self.tx = []

    def write(self, data):
        self.tx.append(json.loads(data))
        return len(data)

    def read(self, n):
        r = self.rx[:n]
        del self.rx[:n]
        return r

    @property
    def in_waiting(self):
        return len(self.rx)


class Pub:
    def __init__(self):
        self.sent = []

    def get_subscription_count(self):
        return 1

    def publish(self, msg):
        self.sent.append(json.loads(msg.data))


class BridgeChecks(unittest.TestCase):
    def setUp(self):
        self.p = Port()
        self.b = api.Bridge(self.p)
        self.tag = "9876543210abcdef"
        self.send(type="hello", client="INNO_CHESS")
        self.fen = self.b.backend.board.fen()

    def last(self):
        return [m for m in self.p.tx if m["type"] in ("done", "error")][-1]

    def send(self, **d):
        self.p.rx.extend((api.compact({"v": 2, "sid": self.tag, **d}) + "\n").encode())
        self.b.poll()

    def test_handshake_and_dupe(self):
        self.assertEqual(
            [p["type"] for p in self.p.tx], ["ready", "status", "state", "joints"]
        )
        self.assertEqual(self.p.tx[0]["mode"], "demo")
        self.send(type="cmd", op="jog", id=1, arm=2, joint=1, delta=-0.005)
        self.send(type="cmd", op="jog", id=1, arm=2, joint=1, delta=-0.005)
        self.assertEqual(self.b.backend.q[3], 0.120579)
        self.assertEqual(self.b.backend.q[0], 0.125579)

    def test_bad_inputs(self):
        for extra in [
            dict(arm=0),
            dict(arm=1, joint=9),
            dict(arm=2, delta=50),
            dict(arm=1, sid="ffff123456781111"),
            dict(arm=1, a=True),
        ]:
            self.send(
                **dict(dict(type="cmd", id=1, op="jog", joint=1, delta=0.005), **extra)
            )
        self.assertEqual(self.b.seq, 0)
        self.p.rx.extend(b"x" * 1100 + b"\n{}\n[]\n")
        self.send(type="cmd", op="set_home", id=2, arm=1)
        self.assertEqual(self.b.seq, 2)

    def test_stale_replay(self):
        self.b.last -= 4
        self.send(type="cmd", id=1, op="set_home", arm=1)
        self.assertIsNone(self.b.sid)
        self.send(type="hello", client="INNO_CHESS")
        self.assertIsNone(self.b.sid)

    def test_expire_plan(self):
        self.send(type="cmd", op="plan", id=2, square="a8", arm=2)
        token = self.b.backend.plan[0]
        self.send(type="cmd", op="execute", id=3, square="a8", arm=1, token=token)
        self.assertEqual(self.p.tx[-1]["type"], "error")
        self.b.backend.plan = (token, 2, "a8", -1)
        self.send(type="cmd", op="execute", id=4, square="a8", arm=2, token=token)
        self.assertEqual(self.p.tx[-1]["type"], "error")

    def test_legal_and_stop(self):
        self.send(
            type="cmd",
            op="start",
            id=1,
            roles=["human", "ai"],
            minutes=5,
            level="easy",
            fen=self.fen,
        )
        self.send(type="cmd", op="move", id=2, uci="e2e5", fen=self.fen, arm=1)
        self.assertEqual(self.p.tx[-1]["type"], "error")
        self.send(type="cmd", op="move", id=3, uci="e2e4", fen=self.fen, arm=1)
        self.assertEqual(self.p.tx[-1]["pending"], "e2e4")
        self.send(type="cmd", op="stop", id=4, arm=0)
        self.assertIsNone(self.b.backend.operation)
        self.assertTrue(self.b.backend.paused)
        self.assertEqual(self.b.backend.board.fen(), self.fen)

    def test_scenario_start_and_unknown_fen(self):
        fen = api.SCENARIOS["Promotion a7a8q"]
        self.send(type="cmd", op="start", id=1, roles=["human", "human"], minutes=0,
                  level="easy", fen="4k3/8/8/8/8/8/8/4K3 w - - 0 1")
        self.assertEqual(self.p.tx[-1]["type"], "error")
        self.send(type="cmd", op="start", id=2, roles=["human", "human"], minutes=0,
                  level="easy", fen=fen)
        done = self.p.tx[-2]
        self.assertEqual((done["type"], done["fen"], done["verified"]), ("done", fen, True))
        self.send(type="cmd", op="move", id=3, uci="a7a8q", fen=fen, arm=1)
        self.assertEqual(self.p.tx[-1]["pending"], "a7a8q")

    def test_manual_options_validation(self):
        ok = dict(type="cmd", op="plan", square="e4", arm=1)
        for i, extra in enumerate([dict(), dict(piece="knight", z=True, ik="raw", strict=False, home=True)], 1):
            self.send(**dict(ok, id=i, **extra))
            self.assertEqual(self.last()["type"], "done")
            self.assertIn("token", self.last())
        for j, bad in enumerate([dict(piece="dragon"), dict(z=1), dict(ik="x"), dict(strict="yes"),
                                 dict(extra=1)], 3):
            before = self.b.seq
            self.send(**dict(ok, id=j, **bad))
            self.assertEqual(self.b.seq, before)

    def test_joint_targets(self):
        self.send(type="cmd", op="plan_joints", id=1, arm=2, j2=45.5, j3=-30)
        token = self.last()["token"]
        self.send(type="cmd", op="run_joints", id=2, arm=2, j2=45.5, j3=-31, token=token)
        self.assertEqual(self.last()["type"], "error")
        self.send(type="cmd", op="plan_joints", id=3, arm=2, j2=45.5, j3=-30, ik="raw", strict=False)
        token = self.last()["token"]
        self.send(type="cmd", op="run_joints", id=4, arm=2, j2=45.5, j3=-30, token=token)
        self.assertEqual(self.last()["type"], "done")
        self.assertAlmostEqual(self.b.backend.q[4], 0.7942, places=3)
        before = self.b.seq
        self.send(type="cmd", op="plan_joints", id=9, arm=1, j2=170, j3=0)
        self.assertEqual(self.b.seq, before)

    def test_ros_callbacks(self):
        self.b.mode = "ros"
        ros = api.ROS.__new__(api.ROS)
        ros.startup = Obj(pending=None, mode="sim", running=lambda: False)
        ros.b = self.b
        ros.String = Obj
        ros.link, ros.req = Pub(), Pub()
        ros.rclpy = Obj(spin_once=lambda *a, **kw: None)
        ros.node = Obj(get_node_names_and_namespaces=lambda: [("planar_interactive_controls", "/")])
        self.b.backend = ros
        ros.begin()

        def msg(**kwargs):
            return Obj(data=json.dumps(kwargs))

        self.send(type="cmd", op="set_home", id=1, arm=1)
        self.assertEqual(ros.req.sent, [])
        self.assertTrue(any(p["type"] == "error" for p in self.p.tx))
        ros.status(
            msg(
                sid=self.tag,
                mode="ros",
                nodes={n: "ready" for n in api.NODES},
                caps=["set_home"],
            )
        )
        self.send(type="cmd", op="set_home", id=2, arm=1)
        self.assertEqual(ros.req.sent[-1]["sid"], self.tag)
        ros.reply(msg(sid=self.tag, v=2, type="done", id=2))
        self.assertEqual(ros.outstanding, 2)
        ros.reply(msg(sid=self.tag, v=2, type="ack", id=2))
        ros.reply(msg(sid=self.tag, v=2, type="done", id=2))
        self.assertEqual(self.p.tx[-1]["type"], "done")
        self.assertIsNone(ros.outstanding)
        ros.state(
            msg(sid=self.tag, synchronized=True, blocked=False, pending_move=None, fen=self.fen)
        )
        self.assertTrue(self.p.tx[-1]["synced"])
        for a in [2, 1]:
            ros.joints(
                Obj(
                    name=[f"robot{a}_joint{i}" for i in [2, 3, 1]],
                    position=[0.7 * a, 0.8, 0.01 * a],
                )
            )
        self.assertEqual(self.p.tx[-1]["q"], [0.01, 0.7, 0.8, 0.02, 1.4, 0.8])
        self.b.expire()
        self.assertFalse(ros.link.sent[-1]["online"])


if __name__ == "__main__":
    unittest.main()

def test_launch_no_arbitrary_arguments():
    for op in ("start_bridge","start_rviz"):
        packet=dict(op=op,v=2,type="cmd",sid="a1b2c3d4e5f60718",id=1)
        assert api.valid_cmd(packet)
        assert not api.valid_cmd(dict(packet,command="other"))
        assert not api.valid_cmd(dict(packet,port="/dev/ttyUSB9"))


def test_stale_sessions_do_not_publish_state():
    bridge = api.Bridge(Port(), "demo")
    bridge.sid = "1234567890abcdef"
    relay = api.ROS.__new__(api.ROS)
    relay.b = bridge
    relay.state(Obj(data=json.dumps(dict(sid="0000000000000000",
        fen=bridge.backend.board.fen(), synchronized=True, blocked=False))))
    assert not bridge.port.tx


def test_four_demo_modes_stop_restart_new_game():
    for roles in (["human", "human"], ["human", "ai"], ["ai", "human"], ["ai", "ai"]):
        peer = BridgeChecks()
        peer.setUp()
        start = dict(op="start", roles=roles, level="medium", minutes=0, fen=peer.fen)
        peer.send(type="cmd", id=1, **start)
        assert peer.last()["type"] == "done"
        move = dict(op="move", uci="e2e4") if roles[0] == "human" else dict(op="ai", level="medium")
        peer.send(type="cmd", id=2, arm=1, fen=peer.fen, **move)
        assert peer.b.backend.operation
        peer.send(type="cmd", id=3, op="stop", arm=0)
        assert not peer.b.backend.operation
        peer.send(type="cmd", id=4, op="restart", confirmed=True)
        assert peer.last()["verified"] and peer.last()["fen"] == peer.fen
        peer.send(type="cmd", id=5, **start)
        assert peer.last()["type"] == "done"
