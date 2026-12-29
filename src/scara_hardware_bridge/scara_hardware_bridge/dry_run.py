import argparse,json
from pathlib import Path
from .joint_conversion import HardwareConfig,JointConverter
from .trajectory_bridge import convert_trajectory
def main():
 p=argparse.ArgumentParser();p.add_argument('--config',default=str(Path(__file__).parents[1]/'config/hardware.yaml'));p.add_argument('--robot',choices=['robot1','robot2'],default='robot1');p.add_argument('--j2',type=float);p.add_argument('--j3',type=float);p.add_argument('--trajectory-json');a=p.parse_args();c=HardwareConfig.load(a.config);conv=JointConverter(c,a.robot)
 if a.trajectory_json:r=convert_trajectory(json.loads(Path(a.trajectory_json).read_text()),conv)
 else:
  if a.j2 is None or a.j3 is None:p.error('--j2 and --j3 are required unless --trajectory-json is used')
  x=conv.target(a.j2,a.j3);r={'robot':a.robot,'target':x,'legacy_degree_commands':[f"X{a.j2-90:.6f}",f"Y{a.j3:.6f}"],'synchronized_segment':f"SEG 1 {x['absolute_steps']['j2']} {x['absolute_steps']['j3']}",'axis_order':'firmware X=J2, Y=J3','protocol_warning':'legacy firmware accepts relative degrees only; synchronized firmware uses absolute steps'}
 print(json.dumps(r,indent=2));return 0
