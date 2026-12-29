"""Chromium integration of the actual generated HTML; no ROS / tablet attached.
Run: python gui/tablet_web/tests/browser_v085.py (requires playwright + Chromium).
"""
from pathlib import Path
from playwright.sync_api import sync_playwright
import json, os
import chess

HTML=Path(__file__).resolve().parents[1]/"dist/INNOVATRONICS_Chess.html"
NODES="ros moveit mega uno1 uno2 camera engine".split()
CAPS="restart start move ai pause resume end stop set_home return_home jog gripper plan execute sync set_mode start_bridge start_rviz plan_joints run_joints".split()
FEN=chess.STARTING_FEN

def button(page,a): return page.locator(f'[data-a="{a}"]').first
def click(page,a): button(page,a).click(timeout=3000)
def open_page(browser, size=(1280,800), native=False):
    p=browser.new_page(viewport=dict(width=size[0],height=size[1]))
    p.errors=[]
    p.on("pageerror",lambda err:p.errors.append(str(err)))
    if native:
        p.add_init_script("""window.__sent=[]; window.Tablet={
          connect(){},disconnect(){},send(s){window.__sent.push(JSON.parse(s));return true;}
        };""")
    p.goto(HTML.as_uri(),wait_until="load")
    p.locator('#splash').click()
    return p
def local_game(browser, roles):
    p=open_page(browser)
    click(p,'xmode-game')
    for i,r in enumerate(roles): click(p,f'role-{i}-{r}')
    click(p,'start')
    p.locator('.boardwrap').wait_for(timeout=3000)
    if roles[0]=='You':
        click(p,'sq-e2');click(p,'sq-e4');click(p,'confirm')
    # AI starts automatically offline; detect at least one committed move
    p.locator('.cell.last').first.wait_for(timeout=6000)
    if roles==('AI','AI'): p.wait_for_timeout(1100)
    click(p,'pause')
    assert 'match paused' in p.locator('.matchinfo').inner_text().lower(), p.locator('.matchinfo').inner_text()
    click(p,'resume')
    click(p,'end')
    click(p,'finish')
    assert 'New match' in p.locator('#screen').inner_text()
    assert not p.errors,p.errors
    p.close()
    print("PASS offline", roles)

def native_game(browser):
    p=open_page(browser, size=(960,600),native=True)
    click(p,'connect')
    p.evaluate("window.usbEvent('open','ADB')")
    frames=lambda: p.evaluate("window.__sent")
    sid=frames()[0]['sid']
    def rx(typ,**kw):
        p.evaluate("s=>window.usbEvent('line',s)",json.dumps(dict(v=2,sid=sid,type=typ,**kw)))
    def status(lifecycle, active=True):
        packet=dict(v=2,sid=sid,type="status",nodes={n:'ready' if active else 'unknown' for n in NODES},
           caps=CAPS if active else ['set_mode','start_rviz','start_bridge'],
           exec='sim',modes=['sim','hardware'],lifecycle=lifecycle)
        p.evaluate("""s=>{window.__status=s;window.usbEvent('line',s);
          if(!window.__heartbeat)window.__heartbeat=setInterval(()=>window.usbEvent('line',window.__status),800);
        }""",json.dumps(packet))
    def state(fen=FEN,pending=None,roles=None,paused=False,stopped=False):
        rx('state',fen=fen,synced=pending is None,blocked=False,pending=pending,roles=roles,paused=paused,stopped=stopped)
    def joint():
        rx('joints',q=[.125579,1.570796,0,.125579,1.570796,0])
    def next_cmd(op):
        for _ in range(100):
            if any(x.get('op')==op for x in frames()): break
            p.wait_for_timeout(50)
        else: raise AssertionError(f"Missing {op}: {frames()}")
        return [x for x in frames() if x.get('op')==op][-1]['id']
    def done(id,**fields):
        rx('ack',id=id);rx('done',id=id,**fields)
    rx('ready',peer='laptop',mode='ros');status('idle',False)
    click(p,'xmode-sim');done(next_cmd('set_mode'));status('idle',False)
    click(p,'role-0-AI');click(p,'role-1-AI');click(p,'start')
    rid=next_cmd('start_rviz');rx('ack',id=rid);status('starting',False);status('active');joint();state();rx('done',id=rid)
    p.locator('[data-a="homed"]').wait_for(timeout=5000)
    click(p,'homed');done(next_cmd('start'),fen=FEN,verified=True)
    state(roles=['ai','ai'])
    aid=next_cmd('ai');rx('ack',id=aid);state(pending='e2e4',roles=['ai','ai'])
    p.locator('[data-a=sq-e2].sel').wait_for(timeout=4000)
    p.locator('[data-a=sq-e4].target').wait_for(timeout=4000)
    assert p.locator('[data-a=sq-e2]').get_attribute('aria-label')=='e2 White pawn'
    click(p,'pause')
    b=chess.Board();b.push_uci('e2e4')
    rx('done',id=aid,uci='e2e4',fen=b.fen(),verified=True);state(b.fen(),roles=['ai','ai'])
    done(next_cmd('pause'))
    p.locator('.matchinfo').get_by_text('Match paused',exact=True).wait_for(timeout=3000)
    assert p.locator('[data-a=sq-e4]').get_attribute('aria-label')=='e4 White pawn'
    # check live layout: panel kept on screen, fixed recovery controls visible
    click(p,'live')
    assert p.locator('.live-details').count()==1
    # Telemetry can rebuild the panel once; wait for its settled visible button.
    p.locator('.livefeed [data-a=stop]').wait_for(state='visible',timeout=3000)
    for _ in range(10):
        box=p.locator('.livefeed [data-a=stop]').bounding_box()
        if box: break
        p.wait_for_timeout(50)
    assert box and box['y']+box['height']<=600,box
    click(p,'match');click(p,'end');click(p,'finish')
    eid=next_cmd('end');rx('ack',id=eid)
    rx('progress',id=eid,stage='HOME verified - closing previous ROS session',phase='closing')
    p.evaluate('window.sleepApp()')
    assert not any(x.get('op')=='stop' for x in frames()),'STOP superseded safe shutdown'
    rx('done',id=eid,verified=True,fen=FEN);status('idle',False)
    assert 'New match' in p.locator('#screen').inner_text()
    # idle stale state/joints cannot restore old game from previous session
    state(b.fen(),roles=['ai','ai'],paused=True);joint()
    assert 'New match' in p.locator('#screen').inner_text()
    click(p,'xmode-sim');done(next_cmd('set_mode'));status('idle',False)
    assert button(p,'start').is_enabled()
    assert not p.errors,p.errors
    p.close()
    print("PASS simulated tablet transport: Start, AI highlight, pause after move, End, closing STOP race, stale data, new game, 960x600 controls")

if __name__=='__main__':
    with sync_playwright() as pw:
        browser=pw.chromium.launch(executable_path=os.getenv("CHROMIUM","/usr/bin/chromium"),args=["--no-sandbox","--disable-dev-shm-usage"])
        for roles in [('You','You'),('You','AI'),('AI','You'),('AI','AI')]:
            local_game(browser,roles)
        native_game(browser)
        browser.close()
