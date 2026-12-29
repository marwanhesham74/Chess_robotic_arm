"""Touch end-to-end: browser transport shims, Linux PTY, real Python demo peer."""

from pathlib import Path
import os, sys, pty, threading, json, time, tempfile
import serial, socket
from playwright.sync_api import sync_playwright, expect

root = Path(__file__).resolve().parents[1]
from planar_scara_test.tablet_transport.chess_tablet_bridge import Bridge
from planar_scara_test.tablet_transport.adb_listener import session

shots = os.environ.get("QA_DIR")
if shots:
    Path(shots).mkdir(parents=True, exist_ok=True)
native_js = """
window.Tablet={
 connect(){window.usbEvent('open','ADB Reverse');window.active=true},
 send(s){wireWrite(s+'\\n');return true},
 disconnect(){window.active=false;window.usbEvent('closed','Disconnected')}
};
window.deliver=chunk=>{for(const x of chunk.split('\\n'))if(x)window.usbEvent('line',x)};
"""
web_js = """
Object.defineProperty(navigator,'serial',{value:{requestPort:async()=>({
  getInfo(){return {usbVendorId:0x10c4}},async open(o){if(o.baudRate!==115200)throw Error('baud');window.active=true},
  async close(){window.active=false},
  readable:new ReadableStream({start(c){window.pipe=c}}),
  writable:new WritableStream({write(chunk){return wireWrite(new TextDecoder().decode(chunk))}})
})}});
window.deliver=chunk=>{
 const x=new TextEncoder().encode(chunk);
 pipe.enqueue(x.slice(0,11));pipe.enqueue(x.slice(11));
};
"""
common_js = """
window.busyRead=false;window.active=false;
setInterval(async()=>{
 if(!window.active||window.busyRead||window.silence)return;
 window.busyRead=true;
 try{const chunk=await wirePoll();if(chunk&&window.active)window.deliver(chunk);}
 finally{window.busyRead=false;}
},30);
"""


def exercise(browser, native):
    if native:
        with socket.create_server(("127.0.0.1",0)) as server:
            client=socket.create_connection(server.getsockname())
            port,_=server.accept()
        master=client.fileno()
    else:
        master,slave=pty.openpty()
        port=serial.Serial(os.ttyname(slave),115200,timeout=.012)
    os.set_blocking(master, False)
    peer=Bridge(port)
    if os.environ.get("QA_ROS_SETUP"):
        peer.mode="ros"  # Test-only: demo peer advertises ROS so the app runs its real launch sequence.
    stop = threading.Event()
    errors = []
    frames = []
    carry = bytearray()

    def loop():
        try:
            if native:
                return session(peer,port)
            while not stop.is_set():
                peer.poll()
        except Exception as e:
            if not stop.is_set(): errors.append(str(e))

    def write(s):
        x = json.loads(s)
        if x["type"] == "cmd":
            frames.append(x)
        os.write(master, s.encode("ascii"))

    def poll():
        try:
            carry.extend(os.read(master, 16384))
        except BlockingIOError:
            pass
        n = carry.rfind(b"\n") + 1
        chunk = carry[:n]
        del carry[:n]
        return chunk.decode("ascii")

    t = threading.Thread(target=loop, daemon=True)
    t.start()
    w, h = (960, 600) if native else (1280, 800)
    p = browser.new_page(viewport=dict(width=w, height=h), has_touch=True)
    p.on("pageerror", lambda e: errors.append(str(e)))
    p.expose_function("wirePoll", poll)
    p.expose_function("wireWrite", write)
    p.add_init_script((native_js if native else web_js) + common_js)
    p.set_default_timeout(5500)

    def btn(s):
        return p.locator('[data-a="' + s + '"]').first

    def act(s):
        btn(s).tap()

    def wait(s, ms=6500):
        p.get_by_text(s, exact=False).first.wait_for(timeout=ms)

    def fit():
        assert p.evaluate(
            """[...document.querySelectorAll('#root button')].every(b=>{const r=b.getBoundingClientRect();return r.top>=-2&&r.bottom<=innerHeight+2&&r.left>=-2&&r.right<=innerWidth+2})"""
        )

    def snap(name):
        if shots and not native:
            p.screenshot(path=str(Path(shots) / (name + ".png")))

    try:
        p.goto(
            (
                root
                / ("dist/app/index.html" if native else "dist/INNOVATRONICS_Chess.html")
            ).as_uri()
        )
        p.evaluate("document.querySelector('#splash')?.click()")
        assert btn("start").inner_text().strip()=="Start game"
        assert "Standard game" not in p.locator("body").inner_text()
        act("xmode-sim")
        act("start")
        assert not frames
        act("live")
        act("connect")
        wait("Connected")
        act("settings")
        wait("Board synchronized")
        fit()
        snap("linked")
        act("close")
        act("inspect")
        wait("Board position")
        assert p.locator(".remoteBoard .cell").count() == 64
        act("inspect")
        act("control")
        wait("125.579 mm")
        act("arm-1")
        act("grip-0")
        act("sendControl")
        wait("Gripper OPEN")
        act("grip-1")
        act("sendControl")
        wait("Gripper CLOSED")
        assert not btn("time").count()
        fit()
        snap("manual")
        act("jog-1-0")
        act("sendControl")
        wait("85°")
        assert frames[-1]["arm"] == 2
        act("home")
        act("sendControl")
        wait("125.579 mm")
        act("square")
        act("target-e4")
        wait("Plan ready")
        assert frames[-1]["op"] == "plan" and frames[-1]["square"] == "e4"
        act("execute")
        act("sendControl")
        wait("execute complete")
        assert frames[-1]["op"] == "execute" and frames[-1]["token"]
        # Manual Test options travel with the plan; execute reuses the stored token only.
        act("testopts")
        for x in ("piece-knight", "z-true", "ik-raw", "strict-false", "home-true"):
            act("tset-" + x)
        snap("testopts")
        fit()
        act("close")
        act("square")
        act("target-d4")
        wait("Plan ready")
        f = frames[-1]
        assert f["op"] == "plan" and (f["piece"], f["z"], f["ik"], f["strict"], f["home"]) == (
            "knight", True, "raw", False, True)
        act("execute")
        act("sendControl")
        wait("execute complete")
        act("joints")
        act("jd-j2-m10")
        act("jd-j3-p10")
        snap("joints")
        fit()
        act("jplan")
        wait("Plan ready")
        f = frames[-1]
        assert f["op"] == "plan_joints" and (f["j2"], f["j3"]) == (80, 10)
        act("jrun")
        act("sendControl")
        wait("run joints complete")
        f = frames[-1]
        assert f["op"] == "run_joints" and (f["j2"], f["j3"]) == (80, 10) and f["token"]
        act("match")
        act("role-1-You")
        act("start")
        act("homed")
        wait("White to move")
        if os.environ.get("QA_ROS_SETUP"):
            assert frames[-2]["op"] == "start_rviz" and frames[-1]["op"] == "start"
            print("PASS mocked ROS launch -> HOME confirmation -> start",flush=True)
            return
        act("sq-e2")
        act("sq-e5")
        wait("Illegal move")
        assert frames[-1]["op"] == "start"
        act("sq-e4")
        act("confirm")
        wait("Demo - checking")
        snap("pending")
        assert btn("sq-e2").locator("svg").count() == 1
        wait("Black to move")
        assert btn("sq-e4").locator("svg").count() == 1
        act("sq-e7")
        act("sq-e5")
        act("confirm")
        wait("White to move")
        assert frames[-1]["uci"] == "e7e5" and frames[-1]["arm"] == 2
        act("live")
        wait("125.579 mm")
        snap("serial_live")
        fit()
        act("match")
        act("pause")
        wait("Paused by laptop")
        act("resume")
        wait("Select a white piece")
        act("sq-g1")
        act("sq-f3")
        act("confirm")
        wait("Demo - checking")
        act("stop")
        wait("Stop acknowledged")
        assert frames[-1]["op"] == "stop"
        assert btn("sq-g1").locator("svg").count() == 1
        act("sync")
        act("verified")
        wait("Laptop confirmed")
        act("resume")
        wait("Select a white piece")
        act("end")
        act("finish")
        wait("New match")
        act("serialSetup")
        act("scenario")
        act("scn-3")
        snap("scenario")
        act("start")
        act("homed")
        wait("White to move")
        assert frames[-1]["op"] == "start" and frames[-1]["fen"].startswith("r3k2r/8/8/8/8/8/8/R3K2R")
        assert btn("sq-a1").locator("svg").count() == 1 and btn("sq-e2").locator("svg").count() == 0
        act("end")
        act("finish")
        wait("New match")
        act("serialSetup")
        act("scenario")
        act("scn-0")
        act("role-1-AI")
        act("start")
        act("homed")
        wait("Your move")
        act("sq-d2")
        act("sq-d4")
        act("confirm")
        wait("Demo - checking")
        wait("Laptop AI")
        wait("Your move")
        assert frames[-1]["op"] == "ai"
        act("history")
        assert p.locator(".moves .row span").last.inner_text() != "—"
        act("close")
        act("settings")
        act("traffic")
        wait("Link log")
        snap("traffic")
        act("close")
        # Unplug once a real move request is outstanding. No fallback, retry, or local commit.
        act("sq-e2")
        act("sq-e4")
        act("confirm")
        wait("Demo - checking")
        p.evaluate(
            "window.silence=true;window.Tablet?window.Tablet.disconnect():window.pipe.close()"
        )
        wait("Match paused")
        wait("Reconnect")
        assert btn("sq-e2").locator("svg").count() == 1
        act("control")
        wait("Manual control locked")
        assert [f["id"] for f in frames] == list(range(1, len(frames) + 1))
        assert len(set(f["sid"] for f in frames)) == 1
        assert not errors, errors
        print(
            "PASS",
            "APK UI / native shim" if native else "standalone HTML / Web Serial shim",
            len(frames),
            "requests over TCP" if native else "requests over PTY",
            flush=True,
        )
    except Exception:
        print(p.locator("body").inner_text()[:850], errors, frames[-2:], flush=True)
        snap("failure")
        raise
    finally:
        p.close()
        stop.set()
        if native: client.close()
        t.join(1)
        port.close()
        if not native:
            os.close(master)
            os.close(slave)


if __name__ == "__main__":
    with sync_playwright() as pw:
        b = pw.chromium.launch(
            executable_path=os.environ.get("CHROMIUM_PATH"),
            args=["--enable-unsafe-swiftshader", "--use-angle=swiftshader"],
        )
        exercise(b, True)
        if not os.environ.get("QA_ROS_SETUP"): exercise(b, False)
        b.close()
