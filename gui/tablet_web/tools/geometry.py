"""Rebuild the visual rig from the included bench profile and SCARA Xacro."""
import json
from pathlib import Path
from xml.etree import ElementTree as ET
import yaml
import numpy as np
from scipy.spatial.transform import Rotation
p=Path(__file__).resolve().parents[1]/'assets/cad'
geo=yaml.safe_load((p/'workcell_bench_preview.yaml').read_text())
macro=ET.parse(p/'scara_v2.macro.xacro').getroot()[0]
def mat(xyz,rpy):
    m=np.eye(4)
    m[:3,:3]=Rotation.from_euler('xyz',rpy).as_matrix()
    m[:3,3]=xyz
    return m
def transform(v):
    return mat(v['position'],v['rpy'])
def joint(name):
    j=macro.find("joint[@name='${prefix}"+name+"']/origin")
    xyz=j.get('xyz')
    if name=='joint1':
        xyz=xyz[:xyz.index('$')]+str(-.0859+geo['arm_preview']['slide_origin_offset_y'])+xyz[xyz.index('}')+1:]
    return mat(list(map(float,xyz.split())),list(map(float,j.get('rpy').split())))
def flat(m):return list(np.round(m.flatten(),12))
d={'bench':flat(transform(geo['workcell'])),
    'mounts':[flat(transform(geo['mounts'][name]) @ joint('world_to_base')) for name in ('robot1','robot2')],
    'links':[flat(joint('joint'+str(i))) for i in range(1,6)],
    'tip':geo['tool']['position'],'square':geo['board']['square_size_x'],
    'home':geo['motion']['home']['robot1']}
(p/'rig.json').write_text(json.dumps(d,indent=1)+'\n')
