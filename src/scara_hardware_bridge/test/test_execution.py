"""Exercise the real bridge state machine with an in-memory transport."""
import queue
import threading
from types import SimpleNamespace
import pytest
from scara_hardware_bridge.arduino_bridge_node import ArduinoBridgeNode as Bridge

class Harness:
    to_steps = Bridge.to_steps
    validate = Bridge.validate
    validate_speed = Bridge.validate_speed
    submit = Bridge.submit
    execute_motion = Bridge.execute_motion
    start_cb = Bridge.start_cb
    STEPS_DEG = Bridge.STEPS_DEG
    MAX_STEP_RATE = Bridge.MAX_STEP_RATE
    def __init__(self):
        self.lock=threading.Lock(); self.cancel=threading.Event(); self.start_event=threading.Event(); self.shutdown_event=threading.Event()
        self.busy=False; self.home=True; self.enabled=True; self.link_fault=False; self.position=(0,0); self.jobs=queue.Queue(); self.commands=[]; self.states=[]
    def get_logger(self): return SimpleNamespace(info=lambda *a:None,error=lambda *a:None)
    def set_status(self,token,state,detail=''):
        self.execution_status=(token,state,detail); self.states.append(state)
        if state=='READY': self.start_cb(SimpleNamespace(data=token))
    def send(self,cmd,duration=None): self.commands.append(cmd)

def test_prepare_start_done_and_overlap():
    b=Harness(); b.submit([(-1,1,1)],initial=(0,0),token='a'*32)
    with pytest.raises(ValueError,match='busy'): b.submit([(-1,1,1)])
    job=b.jobs.get(); b.execute_motion(job['rows'],job['token'])
    assert b.commands==['BEGIN 1','SEG -9 9 1000','RUN']
    assert b.states==['PREPARING','READY','RUNNING','DONE']
    assert not b.busy and b.position==(-9,9)

@pytest.mark.parametrize('rows',[[(-236,0,1)],[(-1,0,0)],[(-100,0,.001)],[(-1,0,1)]*129])
def test_reject_before_upload(rows):
    b=Harness()
    with pytest.raises(ValueError):b.submit(rows)
    assert not b.commands and not b.busy

@pytest.mark.parametrize('failure',[InterruptedError('cancel'),TimeoutError('timeout'),RuntimeError('FAULT')])
def test_failure_invalidates_home_and_stops(failure):
    b=Harness();b.busy=True
    def send(cmd,duration=None):
        b.commands.append(cmd)
        if cmd!='STOP':raise failure
    b.send=send;b.execute_motion([(-1,1,1)],'b'*32)
    assert b.commands[-1]=='STOP' and not b.home and not b.enabled and not b.busy
    assert b.states[-1]=='FAILED'

def test_stale_start_ignored():
    b=Harness();b.busy=True;b.execution_status=('a'*32,'READY','')
    b.start_cb(SimpleNamespace(data='b'*32));assert not b.start_event.is_set()
