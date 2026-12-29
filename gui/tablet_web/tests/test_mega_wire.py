"""Real MegaTransport parser with a loopback serial double (not real boards)."""
import sys, queue, threading, time
from pathlib import Path
from types import SimpleNamespace as O
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/"src/scara_hardware_bridge"))
from scara_hardware_bridge.mega_transport import MegaTransport

class FakeSerial:
    def __init__(self):
        self.rx=queue.Queue()
        self.tx=[]
    @property
    def in_waiting(self): return 1
    def read(self,size):
        try: return self.rx.get(timeout=.02)
        except queue.Empty:return b''
    def write(self,payload):
        self.tx.append(payload)
        arm=payload[:2]
        for part in [arm+b' A',b'CK\r',b'\n']:self.rx.put(part)
        return len(payload)
def test_routed_grip_ack_and_no_multi_command():
    t=MegaTransport.__new__(MegaTransport)
    t.serial=FakeSerial(); t.queues={a:queue.Queue() for a in ('R1','R2')}
    t.faults={'R1':False,'R2':False};t.closed=threading.Event();t.write_lock=threading.Lock()
    thr=threading.Thread(target=t.read_loop,daemon=True);thr.start()
    try:
        a,b=t.channel('R1'),t.channel('R2')
        a.write(b'GRIP 100\n'); b.write(b'GRIP 0\n')
        assert a.read(4)==b'ACK\n' and b.read(4)==b'ACK\n'
        assert t.serial.tx==[b'R1 GRIP 100\n',b'R2 GRIP 0\n']
        with pytest.raises(ValueError):a.write(b'GRIP 0\nRUN\n')
    finally:t.closed.set();thr.join(1)
