"""Persistent Robot1 serial owner; start once per hardware session."""
import argparse,json,os,socket,threading,yaml,re
from pathlib import Path
from .serial_interface import SerialInterface
SOCKET='/tmp/scara_hardware_bridge.sock'
class Daemon:
 def __init__(self,cfg):
  s=cfg['serial'];self.t=SerialInterface('HARDWARE',s['port'],s['baud'],s.get('timeout_s',2),False);self.cfg=cfg;self.lock=threading.Lock();self.home=False;self.enabled=False;self.running=True;self.completed=set();self.active=None
 def command(self,c):
  with self.lock:
   if c=='set-home':r=self.t.set_home();self.home=True
   elif c=='enable':
    if not self.home:raise RuntimeError('SET_HOME required')
    r=self.t.enable();self.enabled=True
   elif c=='disable':r=self.t.disable();self.enabled=False
   elif c=='stop':r=self.t.stop();self.enabled=False
   elif c=='test-j2':
    if not self.home or not self.enabled: raise RuntimeError('SET_HOME and enable required')
    r=self.t.send_segment('SEG 1000 -9 0')
   elif c=='test-j3':
    if not self.home or not self.enabled: raise RuntimeError('SET_HOME and enable required')
    r=self.t.send_segment('SEG 1000 0 9')
   elif c=='status' or c=='connect':r={**self.t.status(),'home_confirmed':self.home,'enabled':self.enabled,'port':self.t.port}
   elif c=='home':
    if not self.home or not self.enabled: raise RuntimeError('SET_HOME and enable required')
    r=self.t.send_segment('SEG 1000 0 0')
   elif isinstance(c,dict) and c.get('command')=='move':
    if not self.home or not self.enabled: raise RuntimeError('SET_HOME and enable required')
    try:j2=float(c['j2']);j3=float(c['j3']);duration=float(c['duration'])
    except (KeyError,TypeError,ValueError):raise RuntimeError('move requires numeric j2, j3 and duration')
    if not (-90.0<=j2<=90.0 and -90.0<=j3<=90.0):raise RuntimeError('joint target exceeds ±90 degree limits')
    if duration<=0:raise RuntimeError('duration must be positive')
    motor=self.cfg.get('motor',{});scale=float(motor.get('steps_per_revolution',200))*float(motor.get('microsteps',1))*float(motor.get('gearbox_ratio',16.0))/360.0
    max_speed=float(self.cfg.get('limits',{}).get('max_speed_deg_s',30.0))
    if max(abs(j2),abs(j3))/duration>max_speed:raise RuntimeError('requested speed exceeds configured limit')
    x=int(round(j2*scale));y=int(round(j3*scale));ms=max(1,int(round(duration*1000)))
    r=self.t.send_segment(f'SEG {ms} {x} {y}')
    r.update({'j2_deg':j2,'j3_deg':j3,'j2_absolute_steps':x,'j3_absolute_steps':y,'duration_s':duration})
   elif isinstance(c,dict) and c.get('command')=='trajectory':
    if not self.home or not self.enabled: raise RuntimeError('SET_HOME and enable required')
    tid=str(c.get('trajectory_id',''))
    if not tid: raise RuntimeError('trajectory_id required')
    if tid in self.completed or tid==self.active: raise RuntimeError('duplicate trajectory rejected')
    segs=c.get('segments',[])
    if not segs or len(segs)>1000: raise RuntimeError('invalid trajectory segment count')
    for seg in segs:
     m=re.fullmatch(r'SEG ([1-9][0-9]{0,8}) (-?[0-9]+) (-?[0-9]+)',str(seg))
     if not m: raise RuntimeError(f'invalid synchronized segment: {seg!r}')
     if int(m.group(1))>600000: raise RuntimeError('segment duration exceeds controller limit')
    self.active=tid
    try:
     # SerialInterface is the sole reader and waits for ACK then DONE per segment.
     result=self.t.send_buffered(segs);self.completed.add(tid)
     r={'trajectory_id':tid,'segments':len(segs),'completion':'DONE','responses':result}
    finally:self.active=None
   else:raise RuntimeError('unknown command')
   return r
 def serve(self):
  try:os.unlink(SOCKET)
  except FileNotFoundError:pass
  srv=socket.socket(socket.AF_UNIX,socket.SOCK_STREAM);srv.bind(SOCKET);srv.listen(4)
  try:
   while self.running:
    conn,_=srv.accept()
    with conn:
     try:
      payload=json.loads(conn.recv(65536).decode())
      conn.sendall((json.dumps(self.command(payload.get('command',payload)))+'\n').encode())
     except Exception as e:
      self.home=False;self.enabled=False
      conn.sendall((json.dumps({'error':str(e),'calibration_invalidated':True})+'\n').encode())
  finally:srv.close();self.t.close()
def main():
 p=argparse.ArgumentParser();p.add_argument('--config',default=str(Path(__file__).parents[1]/'config/hardware.yaml'));a=p.parse_args();d=Daemon(yaml.safe_load(open(a.config)));print(f'Persistent bridge owns {d.t.port}; no motion issued.');d.serve()
