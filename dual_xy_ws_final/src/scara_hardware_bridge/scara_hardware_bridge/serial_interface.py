"""Explicit serial transport. DRY_RUN never opens a port."""
import time,re
class SerialInterface:
 def __init__(self,mode='DRY_RUN',port='/dev/ttyACM0',baud=115200,timeout_s=2.,calibrated=False):
  self.mode=mode.upper();self.port=port;self.baud=baud;self.timeout_s=timeout_s;self.serial=None;self.home_confirmed=calibrated
  if self.mode=='HARDWARE':
   # Port opening is permitted before calibration; the daemon gates enable/motion.
   import serial
   self.serial=serial.Serial(port,baudrate=baud,timeout=timeout_s);time.sleep(2.0);self.serial.reset_input_buffer()
   self._command('STATUS',('STATUS',))
 def connect(self): return self.mode=='HARDWARE' and self.serial is not None
 def _command(self,command,accepted):
  if self.mode!='HARDWARE': return {'command':command,'ack':'DRY_RUN','sent':False}
  self.serial.write((command.rstrip()+'\n').encode()); line=self.serial.readline().decode(errors='replace').strip()
  if not any(line.startswith(x) for x in accepted): raise RuntimeError(f'Arduino fault/timeout: {line!r}')
  return {'command':command,'ack':line,'sent':True}
 def status(self):
  if self.mode!='HARDWARE': return {'connected':False,'ack':'DRY_RUN'}
  self.serial.write(b'STATUS\n');line=self.serial.readline().decode(errors='replace').strip()
  if line.startswith('FAULT'): raise RuntimeError(line)
  m=re.fullmatch(r'STATUS J2=(-?\d+) J3=(-?\d+)',line)
  if not m: raise RuntimeError(f'Arduino fault/timeout: {line!r}')
  return {'connected':True,'status':line,'ack':'STATUS','j2_steps':int(m.group(1)),'j3_steps':int(m.group(2))}
 def set_home(self): self.home_confirmed=True;return self._command('SET_HOME',('ACK SET_HOME',))
 def enable(self): return self._command('ENABLE 1',('ACK ENABLE',))
 def disable(self): return self._command('ENABLE 0',('ACK DISABLE',))
 def stop(self): return self._command('ABORT',('ACK ABORT',))
 def send_segment(self,segment):
  if self.mode!='HARDWARE': return {'command':segment,'ack':'DRY_RUN','completion':'DRY_RUN','sent':False}
  self.serial.write((segment+'\n').encode());ack=self.serial.readline().decode(errors='replace').strip()
  if ack.startswith('FAULT'): raise RuntimeError(ack)
  if ack!='ACK SEG': raise RuntimeError(f'Arduino fault/timeout: {ack!r}')
  while True:
   line=self.serial.readline().decode(errors='replace').strip()
   if line=='DONE': return {'command':segment,'ack':'ACK SEG','completion':'DONE','sent':True}
   if line.startswith('FAULT'): raise RuntimeError(line)
 def send_buffered(self,segments):
  """Validate/stream segments without waiting for a per-point motion pause."""
  return [self.send_segment(s) for s in segments]
 def close(self):
  if self.serial is not None:self.serial.close();self.serial=None
