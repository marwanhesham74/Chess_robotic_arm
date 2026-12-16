from dataclasses import dataclass
import yaml
@dataclass
class JointSetting: direction_sign:int=1; calibration_offset_deg:float=0.0
@dataclass
class HardwareConfig:
 steps_per_revolution:int=200; microsteps:int=1; gearbox_ratio:float=12.8; joints:dict=None; robots:dict=None
 @classmethod
 def load(cls,path):
  with open(path) as f:d=yaml.safe_load(f)
  m=d.get('motor',{});base=m.get('joints',{});j={k:JointSetting(int(v.get('direction_sign',1)),float(v.get('calibration_offset_deg',0))) for k,v in base.items()}; robots={}
  for arm,vals in d.get('robots',{}).items(): robots[arm]={k:JointSetting(int(v.get('direction_sign',j.get(k,JointSetting()).direction_sign)),float(v.get('calibration_offset_deg',j.get(k,JointSetting()).calibration_offset_deg))) for k,v in vals.items()}
  return cls(int(m.get('steps_per_revolution',200)),int(m.get('microsteps',1)),float(m.get('gearbox_ratio',12.8)),j,robots)
class JointConverter:
 HOME_DEG={'j2':90.,'j3':0.}
 def __init__(self,config,robot,current_steps=None):self.cfg=config;self.robot=robot;self.current_steps=dict(current_steps or {'j2':0,'j3':0})
 def _setting(self,j):return self.cfg.robots.get(self.robot,{}).get(j,self.cfg.joints.get(j,JointSetting()))
 def model_to_hardware_deg(self,j,model_deg):
  if j not in self.HOME_DEG:raise ValueError('only planar J2 and J3 are supported')
  s=self._setting(j);return s.direction_sign*(float(model_deg)-self.HOME_DEG[j])+s.calibration_offset_deg
 def steps(self,j,model_deg):return int(round(self.model_to_hardware_deg(j,model_deg)*self.cfg.steps_per_revolution*self.cfg.microsteps*self.cfg.gearbox_ratio/360.))
 def target(self,j2_deg,j3_deg):
  absolute={'j2':self.steps('j2',j2_deg),'j3':self.steps('j3',j3_deg)};relative={j:absolute[j]-self.current_steps.get(j,0) for j in absolute};self.current_steps.update(absolute)
  return {'model_deg':{'j2':float(j2_deg),'j3':float(j3_deg)},'hardware_deg':{j:self.model_to_hardware_deg(j,x) for j,x in (('j2',j2_deg),('j3',j3_deg))},'absolute_steps':absolute,'relative_steps':relative}
