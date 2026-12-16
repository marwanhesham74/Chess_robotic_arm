import argparse,json,socket
SOCKET='/tmp/scara_hardware_bridge.sock'
def main():
 p=argparse.ArgumentParser();p.add_argument('--confirm-physical',action='store_true');p.add_argument('command',choices=['connect','status','set-home','enable','disable','stop','home','test-j2','test-j3','move']);p.add_argument('--j2',type=float);p.add_argument('--j3',type=float);p.add_argument('--duration',type=float);a=p.parse_args()
 if not a.confirm_physical and a.command in ('set-home','enable','home','test-j2','test-j3','move'):p.error('--confirm-physical required')
 if a.command=='move' and (a.j2 is None or a.j3 is None or a.duration is None):p.error('move requires --j2, --j3 and --duration')
 with socket.socket(socket.AF_UNIX,socket.SOCK_STREAM) as s:
  s.connect(SOCKET);payload={'command':a.command}
  if a.command=='move':payload.update(j2=a.j2,j3=a.j3,duration=a.duration)
  s.sendall((json.dumps(payload)+'\n').encode());print(s.recv(4096).decode().strip())
